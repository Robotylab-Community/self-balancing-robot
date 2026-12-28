// Two-wheeled self-balancing robot: ESP32 + MPU6050 + TB6612FNG.
//
// Hold the robot upright and it starts balancing by itself. After a fall, lean it
// over and stand it up again. BOOT button = set the balance angle.
// Run tests/calibration_test once before the first use.
//
// Blue LED:
//   slow blink = waiting to be held upright    on = balancing
//   fast blink = sensor not answering, or not calibrated
//   off = stopped by command, or the program is not running

#include <Wire.h>
#include <Preferences.h>
#include <math.h>

#include "Config.h"

struct Motor
{
    int pwm, in1, in2;
    bool invert;
};

struct Sample
{
    float ax, ay, az;   // g
    float gy, gz;       // deg/s
};

// Saved in flash. Must match tests/calibration_test
struct Calibration
{
    float gyroBiasY;    // deg/s
    float accZOffset;   // g
    float zeroAngle;    // deg, sensor angle at the balance point
};

enum Mode { OFF, HAND, COUNTDOWN, BALANCE };

const Motor MOTOR_A = {PWMA, AIN1, AIN2, MOTOR_A_INVERT};
const Motor MOTOR_B = {PWMB, BIN1, BIN2, MOTOR_B_INVERT};

// Can be changed from the Serial Monitor until the next restart
float kp = DEFAULT_KP, ki = DEFAULT_KI, kd = DEFAULT_KD;
float minPwm = DEFAULT_MIN_PWM;
float speedBrake = DEFAULT_SPEED_BRAKE;
float driftGain = DEFAULT_DRIFT_GAIN;
float trim = 0.0f;                      // deg

Calibration cal;
bool directionOk = false;

Mode mode = OFF;
bool autoArmed = AUTO_START;            // cleared by the x command
bool needsLean = false;                 // set by every stop
unsigned long uprightSinceMs = 0;

bool filterReady = false;
float angle = 0, tilt = 0, integral = 0, output = 0;
float wheelSpeed = 0;                   // estimate, -1..1
float driftLean = 0;                    // deg, learned while balancing

int failuresInARow = 0;
unsigned long failedReads = 0;
unsigned long previousUs = 0, modeMs = 0, fullPowerMs = 0, lastPrintMs = 0;

char line[16];                          // command being typed
int lineLength = 0;
unsigned long lastCharMs = 0;

void stopMotors(const char *reason, bool lockAuto = false);

void updateLed()
{
    bool on = mode != OFF;
    if (mode == OFF && autoArmed && directionOk) on = (millis() / 500) % 2;
    digitalWrite(LED_PIN, on);
}

void blinkFast(unsigned long ms)
{
    for (unsigned long start = millis(); millis() - start < ms;)
    {
        digitalWrite(LED_PIN, (millis() / 100) % 2);
        delay(10);
    }
}

void setup()
{
    Serial.setTxBufferSize(1024);       // printing must not delay the control loop
    Serial.begin(115200);
    setupMotor(MOTOR_A);
    setupMotor(MOTOR_B);
    pinMode(LED_PIN, OUTPUT);
    pinMode(BOOT_BUTTON, INPUT_PULLUP);
    delay(500);
    Serial.println("\n===== SELF-BALANCING ROBOT =====");

    if (!loadSettings())
    {
        Serial.println("NOT CALIBRATED. Run tests/calibration_test first.");
        while (true) blinkFast(1000);
    }
    Serial.printf("Calibration loaded: zeroAngle=%.2f\n", cal.zeroAngle);

    Wire.begin(SDA_PIN, SCL_PIN);
    Wire.setClock(400000);
    Wire.setTimeOut(10);
    while (!startSensor())
    {
        Serial.println("FAIL: MPU6050 not answering. Check VCC, GND, SDA, SCL.");
        blinkFast(1000);
    }

    startTelemetry();
    showSettings();
    Serial.println("AUTO START: hold the robot upright. x = stop\n");
    previousUs = micros();
    uprightSinceMs = millis();
}

void loop()
{
    readCommands();
    checkBootButton();
    updateLed();

    unsigned long now = micros();
    if (now - previousUs < LOOP_US) return;
    float dt = (now - previousUs) / 1000000.0f;
    previousUs = now;

    if (dt > 0.05f)
    {
        if (mode != OFF) stopMotors("the control loop stalled");
        filterReady = false;
    }

    Sample s;
    if (!readSample(s))
    {
        failedReads++;
        if (++failuresInARow >= MAX_FAILURES)
        {
            stopMotors("SENSOR LOST");
            blinkFast(1000);
            startSensor();
            failuresInARow = 0;
            previousUs = micros();
        }
        return;
    }
    failuresInARow = 0;

    float rate = s.gy - cal.gyroBiasY;
    float z = s.az - cal.accZOffset;
    float fromAcc = atan2f(-s.ax, sqrtf(s.ay * s.ay + z * z)) * RAD_TO_DEG;
    if (!filterReady)
    {
        angle = fromAcc;
        filterReady = true;
    }
    angle = GYRO_WEIGHT * (angle + rate * dt) + (1.0f - GYRO_WEIGHT) * fromAcc;
    tilt = angle - cal.zeroAngle - trim;
    updateViewAngles(s, rate, dt);

    if (mode == OFF)
    {
        autoStart(rate);
    }
    else if (mode == HAND)
    {
        handCheck();
    }
    else if (mode == COUNTDOWN && millis() - modeMs >= COUNTDOWN_MS)
    {
        if (fabsf(tilt) > START_LIMIT)
        {
            stopMotors("not upright at the start, send g again");
        }
        else
        {
            startBalancing();
        }
    }
    else if (mode == BALANCE)
    {
        balance(rate, dt);
    }

    if (millis() - lastPrintMs >= (mode == OFF ? 1000 : 200))
    {
        lastPrintMs = millis();
        Serial.printf("Tilt: %6.2f | out: %5.0f | drift lean: %5.2f | failed reads: %lu\n",
                      tilt, output, driftLean, failedReads);
    }
}
