// MPU6050 test. The motors never run in this sketch.
// Talks to the sensor registers directly (no library) so that every
// failed I2C read is detected instead of becoming a false angle.
//
// Board: ESP32 Dev Module | Serial Monitor: 115200 baud

#include <Arduino.h>
#include <Wire.h>
#include <math.h>

const int SDA_PIN = 23;
const int SCL_PIN = 22;

// Motor driver inputs, held LOW: PWMA, AIN1, AIN2, PWMB, BIN1, BIN2
const int MOTOR_PINS[] = {27, 18, 21, 32, 25, 14};

const uint8_t REG_CONFIG = 0x1A;
const uint8_t REG_GYRO_CONFIG = 0x1B;
const uint8_t REG_ACCEL_CONFIG = 0x1C;
const uint8_t REG_ACCEL_OUT = 0x3B;
const uint8_t REG_PWR_MGMT_1 = 0x6B;
const uint8_t REG_WHO_AM_I = 0x75;

const float ACC_LSB_PER_G = 16384.0f;   // +-2 g
const float GYRO_LSB_PER_DPS = 65.5f;   // +-500 deg/s

const unsigned long LOOP_US = 5000;     // 200 Hz
const float GYRO_WEIGHT = 0.98f;        // complementary filter

struct Sample
{
    float ax, ay, az;   // g
    float gx, gy, gz;   // deg/s
};

uint8_t mpuAddress = 0;
float biasX = 0, biasY = 0, biasZ = 0;
float angleX = 0, angleY = 0;
float minX, maxX, minY, maxY;
unsigned long previousUs = 0;
unsigned long lastPrintMs = 0;
unsigned long lastStatsMs = 0;
unsigned long failedReads = 0;
int failuresInARow = 0;

// ---------------- I2C ----------------

bool writeReg(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(mpuAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t reg, uint8_t *buffer, size_t length)
{
    Wire.beginTransmission(mpuAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)mpuAddress, (int)length) != length) return false;
    for (size_t i = 0; i < length; i++) buffer[i] = Wire.read();
    return true;
}

bool readSample(Sample &s)
{
    uint8_t b[14];
    if (!readRegs(REG_ACCEL_OUT, b, sizeof(b))) return false;

    int16_t v[7];
    for (int i = 0; i < 7; i++) v[i] = (int16_t)((b[2 * i] << 8) | b[2 * i + 1]);

    // All-zero acceleration means the sensor reset and went back to sleep
    if (v[0] == 0 && v[1] == 0 && v[2] == 0) return false;

    s.ax = v[0] / ACC_LSB_PER_G;
    s.ay = v[1] / ACC_LSB_PER_G;
    s.az = v[2] / ACC_LSB_PER_G;
    s.gx = v[4] / GYRO_LSB_PER_DPS;
    s.gy = v[5] / GYRO_LSB_PER_DPS;
    s.gz = v[6] / GYRO_LSB_PER_DPS;
    return true;
}

// ---------------- ANGLES ----------------

float accAngleX(const Sample &s)
{
    return atan2f(s.ay, s.az) * RAD_TO_DEG;
}

float accAngleY(const Sample &s)
{
    return atan2f(-s.ax, sqrtf(s.ay * s.ay + s.az * s.az)) * RAD_TO_DEG;
}

float wrap180(float a)
{
    while (a > 180.0f) a -= 360.0f;
    while (a < -180.0f) a += 360.0f;
    return a;
}

void resetStats()
{
    minX = maxX = angleX;
    minY = maxY = angleY;
    lastStatsMs = millis();
}

// ---------------- START-UP ----------------

bool findSensor()
{
    Serial.println("[1] Scanning I2C (SDA=23, SCL=22)...");
    mpuAddress = 0;
    int found = 0;

    for (uint8_t a = 1; a < 127; a++)
    {
        Wire.beginTransmission(a);
        if (Wire.endTransmission() == 0)
        {
            Serial.printf("    Device found at 0x%02X\n", a);
            found++;
            if (a == 0x68 || a == 0x69) mpuAddress = a;
        }
    }

    if (mpuAddress == 0)
    {
        Serial.printf("    FAIL: no MPU6050 (devices found: %d). Check VCC, GND, SDA, SCL.\n", found);
        return false;
    }
    return true;
}

bool configureSensor()
{
    uint8_t id = 0;
    if (!readRegs(REG_WHO_AM_I, &id, 1))
    {
        Serial.println("[2] FAIL: the sensor answered, but reading its ID failed.");
        return false;
    }

    Serial.printf("[2] WHO_AM_I = 0x%02X %s\n", id,
                  id == 0x68 ? "(MPU6050: OK)" : "(not the usual 0x68: this may be a clone)");

    bool ok = writeReg(REG_PWR_MGMT_1, 0x01);   // wake up, gyro clock
    delay(100);
    ok &= writeReg(REG_CONFIG, 0x03);           // ~44 Hz low-pass filter
    ok &= writeReg(REG_GYRO_CONFIG, 0x08);      // +-500 deg/s
    ok &= writeReg(REG_ACCEL_CONFIG, 0x00);     // +-2 g
    delay(100);

    if (!ok) Serial.println("    FAIL: could not write the sensor settings.");
    return ok;
}

// Measures the gyro bias only. The angle is NOT zeroed here (see calibration_test).
bool measureGyroBias()
{
    Serial.println("[3] Keep the sensor still for 3 seconds...");
    delay(1000);

    const int N = 400;
    float sum[3] = {0, 0, 0};
    float lo[3] = {1e6f, 1e6f, 1e6f};
    float hi[3] = {-1e6f, -1e6f, -1e6f};

    for (int i = 0; i < N; i++)
    {
        Sample s;
        if (!readSample(s))
        {
            Serial.println("    FAIL: a reading was lost. Check for loose wires.");
            return false;
        }
        float g[3] = {s.gx, s.gy, s.gz};
        for (int k = 0; k < 3; k++)
        {
            sum[k] += g[k];
            lo[k] = min(lo[k], g[k]);
            hi[k] = max(hi[k], g[k]);
        }
        delay(5);
    }

    for (int k = 0; k < 3; k++)
    {
        if (hi[k] - lo[k] > 5.0f)
        {
            Serial.println("    Movement detected, trying again.");
            return false;
        }
    }

    biasX = sum[0] / N;
    biasY = sum[1] / N;
    biasZ = sum[2] / N;
    Serial.printf("    Gyro bias (deg/s): X=%.2f Y=%.2f Z=%.2f\n", biasX, biasY, biasZ);
    return true;
}

void startSensor()
{
    Sample s;
    while (!(findSensor() && configureSensor() && measureGyroBias() && readSample(s)))
    {
        Serial.println("    Retrying in 3 seconds...\n");
        delay(3000);
    }

    angleX = accAngleX(s);
    angleY = accAngleY(s);
    failuresInARow = 0;
    previousUs = micros();
    resetStats();
    Serial.println("[4] SENSOR READY\n");
}

void setup()
{
    for (int pin : MOTOR_PINS)
    {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }

    Serial.begin(115200);
    delay(1000);
    Serial.println("\n===== MPU6050 TEST (motors off) =====");

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);   // slow and tolerant of long jumper wires
    Wire.setTimeOut(20);
    startSensor();
}

// ---------------- MAIN LOOP ----------------

void loop()
{
    unsigned long now = micros();
    if (now - previousUs < LOOP_US) return;
    float dt = (now - previousUs) / 1000000.0f;
    previousUs = now;

    Sample s;
    if (!readSample(s))
    {
        failedReads++;
        if (++failuresInARow >= 5)
        {
            Serial.println("\nERROR: SENSOR LOST. Restarting it...");
            startSensor();
        }
        return;
    }
    failuresInARow = 0;

    float gx = s.gx - biasX;
    float gy = s.gy - biasY;
    float gz = s.gz - biasZ;

    // Gyro for fast changes, accelerometer to cancel the slow drift
    angleX = wrap180(angleX + gx * dt);
    angleY += gy * dt;
    angleX = wrap180(angleX + (1.0f - GYRO_WEIGHT) * wrap180(accAngleX(s) - angleX));
    angleY += (1.0f - GYRO_WEIGHT) * (accAngleY(s) - angleY);

    minX = min(minX, angleX);
    maxX = max(maxX, angleX);
    minY = min(minY, angleY);
    maxY = max(maxY, angleY);

    if (millis() - lastPrintMs >= 250)
    {
        lastPrintMs = millis();
        float total = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
        Serial.printf("AngleX:%7.2f  AngleY:%7.2f | Acc(g) %5.2f %5.2f %5.2f total %4.2f | Gyro(deg/s) %6.1f %6.1f %6.1f\n",
                      angleX, angleY, s.ax, s.ay, s.az, total, gx, gy, gz);
    }

    if (millis() - lastStatsMs >= 5000)
    {
        Serial.printf("--- last 5 s: AngleX moved %.2f deg, AngleY moved %.2f deg, failed reads: %lu ---\n",
                      maxX - minX, maxY - minY, failedReads);
        resetStats();
    }
}
