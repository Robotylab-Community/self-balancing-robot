// MPU6050 calibration. The motors never run in this sketch.
//
// Nothing is zeroed at power-on. Calibration happens only when 'c' is sent
// while the robot is held upright; the result is saved in flash (NVS).
//
// Serial Monitor commands (115200 baud):
//   c = calibrate    s = show saved values    e = erase saved values

#include <Arduino.h>
#include <Wire.h>
#include <Preferences.h>
#include <math.h>

const int SDA_PIN = 23;
const int SCL_PIN = 22;
const uint8_t MPU = 0x68;

// Motor driver inputs, held LOW: PWMA, AIN1, AIN2, PWMB, BIN1, BIN2
const int MOTOR_PINS[] = {27, 18, 21, 32, 25, 14};

const float ACC_LSB_PER_G = 16384.0f;   // +-2 g
const float GYRO_LSB_PER_DPS = 65.5f;   // +-500 deg/s
const unsigned long LOOP_US = 5000;     // 200 Hz
const float GYRO_WEIGHT = 0.98f;        // complementary filter

// Calibration is rejected outside these limits
const int CAL_SAMPLES = 600;            // about 3 seconds
const float MAX_UPRIGHT_ANGLE = 15.0f;  // deg
const float MAX_ANGLE_STD = 0.6f;       // deg
const float MAX_GYRO_RANGE = 12.0f;     // deg/s

struct Sample
{
    float ax, ay, az;   // g
    float gy;           // deg/s
};

struct Calibration
{
    float gyroBiasY;    // deg/s
    float accZOffset;   // g
    float zeroAngle;    // deg, sensor angle when the robot is upright
};

Preferences prefs;
Calibration cal = {0, 0, 0};
bool calibrated = false;

float angle = 0;        // sensor angle; the robot tilt is angle - zeroAngle
bool filterReady = false;
int failuresInARow = 0;
unsigned long failedReads = 0;
unsigned long previousUs = 0;
unsigned long lastPrintMs = 0;
unsigned long lastStatsMs = 0;
float statMin, statMax, statSum;
int statCount = 0;

// ---------------- SENSOR ----------------

bool writeReg(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(MPU);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

bool startSensor()
{
    bool ok = writeReg(0x6B, 0x01);     // wake up, gyro clock
    delay(100);
    ok &= writeReg(0x1A, 0x03);         // ~44 Hz low-pass filter
    ok &= writeReg(0x1B, 0x08);         // +-500 deg/s
    ok &= writeReg(0x1C, 0x00);         // +-2 g
    delay(100);
    return ok;
}

bool readSample(Sample &s)
{
    uint8_t b[14];
    Wire.beginTransmission(MPU);
    Wire.write(0x3B);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom((int)MPU, (int)sizeof(b)) != sizeof(b)) return false;
    for (size_t i = 0; i < sizeof(b); i++) b[i] = Wire.read();

    int16_t ax = (int16_t)((b[0] << 8) | b[1]);
    int16_t ay = (int16_t)((b[2] << 8) | b[3]);
    int16_t az = (int16_t)((b[4] << 8) | b[5]);
    int16_t gy = (int16_t)((b[10] << 8) | b[11]);

    // All-zero acceleration means the sensor reset and went back to sleep
    if (ax == 0 && ay == 0 && az == 0) return false;

    s.ax = ax / ACC_LSB_PER_G;
    s.ay = ay / ACC_LSB_PER_G;
    s.az = az / ACC_LSB_PER_G;
    s.gy = gy / GYRO_LSB_PER_DPS;
    return true;
}

float accAngle(const Sample &s, float zOffset)
{
    float z = s.az - zOffset;
    return atan2f(-s.ax, sqrtf(s.ay * s.ay + z * z)) * RAD_TO_DEG;
}

void restartFilter()
{
    filterReady = false;
    statCount = 0;
    statSum = 0;
    lastStatsMs = millis();
    previousUs = micros();
}

// ---------------- SAVED VALUES ----------------

void loadCalibration()
{
    calibrated = false;
    cal = {0, 0, 0};
    if (!prefs.begin("balance", true)) return;
    Calibration saved;
    if (prefs.getBytesLength("cal") == sizeof(saved) &&
        prefs.getBytes("cal", &saved, sizeof(saved)) == sizeof(saved))
    {
        cal = saved;
        calibrated = true;
    }
    prefs.end();
}

bool saveCalibration(const Calibration &c)
{
    if (!prefs.begin("balance", false)) return false;
    bool ok = prefs.putBytes("cal", &c, sizeof(c)) == sizeof(c);
    prefs.end();
    return ok;
}

void showCalibration()
{
    if (!calibrated)
    {
        Serial.println("NOT CALIBRATED. Hold the robot upright and send: c");
        return;
    }
    Serial.printf("SAVED: zeroAngle=%.2f deg | gyroBiasY=%.2f deg/s | accZOffset=%.3f g\n",
                  cal.zeroAngle, cal.gyroBiasY, cal.accZOffset);
}

// ---------------- CALIBRATION ----------------

bool calibrate()
{
    Serial.println("\nCALIBRATION: hold the robot upright and still.");
    for (int i = 3; i > 0; i--)
    {
        Serial.printf("  starting in %d...\n", i);
        delay(1000);
    }
    Serial.println("  measuring, do not move...");

    double ax = 0, ay = 0, az = 0, gy = 0, angleSum = 0, angleSquares = 0;
    float gyroMin = 1e6f, gyroMax = -1e6f;

    for (int i = 0; i < CAL_SAMPLES; i++)
    {
        Sample s;
        if (!readSample(s))
        {
            Serial.println("REJECTED: a sensor reading was lost. Check the wires.");
            return false;
        }
        ax += s.ax;
        ay += s.ay;
        az += s.az;
        gy += s.gy;
        gyroMin = min(gyroMin, s.gy);
        gyroMax = max(gyroMax, s.gy);
        float a = accAngle(s, 0);
        angleSum += a;
        angleSquares += (double)a * a;
        delay(5);
    }

    Sample m;
    m.ax = ax / CAL_SAMPLES;
    m.ay = ay / CAL_SAMPLES;
    m.az = az / CAL_SAMPLES;
    m.gy = gy / CAL_SAMPLES;

    double meanAngle = angleSum / CAL_SAMPLES;
    float spread = sqrt(max(0.0, angleSquares / CAL_SAMPLES - meanAngle * meanAngle));
    float gyroRange = gyroMax - gyroMin;
    float total = sqrtf(m.ax * m.ax + m.ay * m.ay + m.az * m.az);

    Serial.printf("  angle spread=%.2f deg | gyro range=%.1f deg/s | total=%.2f g\n",
                  spread, gyroRange, total);

    if (spread > MAX_ANGLE_STD || gyroRange > MAX_GYRO_RANGE)
    {
        Serial.println("REJECTED: the robot moved. Send c to try again.");
        return false;
    }
    if (m.az < 0.7f || m.az > 1.3f)
    {
        Serial.println("REJECTED: the sensor is not lying flat (Z should be near 1 g).");
        return false;
    }

    // Upright, the total must be 1 g. The extra is treated as a Z-axis offset.
    Calibration c;
    c.accZOffset = m.az - sqrtf(max(0.0f, 1.0f - m.ax * m.ax - m.ay * m.ay));
    c.gyroBiasY = m.gy;
    c.zeroAngle = accAngle(m, c.accZOffset);

    if (fabsf(c.zeroAngle) > MAX_UPRIGHT_ANGLE)
    {
        Serial.printf("REJECTED: the angle is %.1f deg, too far from upright.\n", c.zeroAngle);
        return false;
    }
    if (!saveCalibration(c))
    {
        Serial.println("REJECTED: could not save to flash.");
        return false;
    }

    loadCalibration();      // use what was really stored
    Serial.println("CALIBRATION SAVED");
    showCalibration();
    return true;
}

void handleCommands()
{
    while (Serial.available())
    {
        char c = Serial.read();
        if (c == 'c')
        {
            calibrate();
            restartFilter();
        }
        else if (c == 's')
        {
            showCalibration();
        }
        else if (c == 'e')
        {
            bool ok = prefs.begin("balance", false) && prefs.remove("cal");
            prefs.end();
            Serial.println(ok ? "Saved values erased." : "Nothing was erased.");
            loadCalibration();
            restartFilter();
        }
    }
}

// ---------------- MAIN ----------------

void setup()
{
    for (int pin : MOTOR_PINS)
    {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }

    Serial.begin(115200);
    delay(1000);
    Serial.println("\n===== CALIBRATION TEST (motors off) =====");

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(100000);
    Wire.setTimeOut(20);

    while (!startSensor())
    {
        Serial.println("FAIL: MPU6050 not answering. Check VCC, GND, SDA, SCL.");
        delay(3000);
    }

    loadCalibration();
    showCalibration();
    Serial.println("Commands: c = calibrate, s = show, e = erase\n");
    restartFilter();
}

void loop()
{
    handleCommands();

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
            Serial.println("ERROR: SENSOR LOST. Restarting it...");
            delay(1000);
            startSensor();
            failuresInARow = 0;
            restartFilter();
        }
        return;
    }
    failuresInARow = 0;

    float fromAcc = accAngle(s, cal.accZOffset);
    if (!filterReady)
    {
        angle = fromAcc;
        filterReady = true;
    }
    angle = GYRO_WEIGHT * (angle + (s.gy - cal.gyroBiasY) * dt) + (1.0f - GYRO_WEIGHT) * fromAcc;

    if (!calibrated)
    {
        if (millis() - lastPrintMs >= 3000)
        {
            lastPrintMs = millis();
            showCalibration();
        }
        return;
    }

    float tilt = angle - cal.zeroAngle;

    if (statCount == 0) statMin = statMax = tilt;
    statMin = min(statMin, tilt);
    statMax = max(statMax, tilt);
    statSum += tilt;
    statCount++;

    if (millis() - lastPrintMs >= 500)
    {
        lastPrintMs = millis();
        Serial.printf("Tilt: %6.2f deg\n", tilt);
    }

    if (millis() - lastStatsMs >= 5000)
    {
        Serial.printf("--- last 5 s: average %.2f, min %.2f, max %.2f, failed reads: %lu ---\n",
                      statSum / statCount, statMin, statMax, failedReads);
        statCount = 0;
        statSum = 0;
        lastStatsMs = millis();
    }
}
