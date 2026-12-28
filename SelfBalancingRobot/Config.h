#pragma once

#include <Arduino.h>

// ---------------- Pins ----------------

const int SDA_PIN = 23;
const int SCL_PIN = 22;

const int PWMA = 27;
const int AIN1 = 18;
const int AIN2 = 21;

const int PWMB = 32;
const int BIN1 = 25;
const int BIN2 = 14;

const int LED_PIN = 2;                  // blue LED on the ESP32 board
const int BOOT_BUTTON = 0;

// ---------------- Motors ----------------

// Flip a value if that wheel turns the wrong way
const bool MOTOR_A_INVERT = true;
const bool MOTOR_B_INVERT = true;

const int PWM_FREQ = 20000;             // Hz, above hearing range
const int PWM_BITS = 8;                 // 0..255
const float MAX_PWM = 200.0f;           // keeps 6 V motors safe on a 7.4 V battery

// ---------------- Sensor ----------------

const uint8_t MPU = 0x68;               // I2C address
const float ACC_LSB_PER_G = 16384.0f;   // +-2 g range
const float GYRO_LSB_PER_DPS = 65.5f;   // +-500 deg/s range
const float GYRO_WEIGHT = 0.99f;        // complementary filter
const int MAX_FAILURES = 3;             // failed reads in a row

// ---------------- Balance ----------------

const unsigned long LOOP_US = 5000;     // 200 Hz

const float DEFAULT_KP = 25.0f;
const float DEFAULT_KI = 150.0f;
const float DEFAULT_KD = 0.8f;
const float DEFAULT_MIN_PWM = 30.0f;    // skips the range where the motors do not turn
const float I_LIMIT = 100.0f;

// There are no wheel encoders, so the smoothed motor output stands in for the
// wheel speed. Driving forward shifts the target angle back, and vice versa.
const float DEFAULT_SPEED_BRAKE = 3.0f; // deg of lean at full speed
const float DEFAULT_DRIFT_GAIN = 3.0f;  // deg/s of lean at full speed
const float DRIFT_LIMIT = 5.0f;         // deg
const float SPEED_FILTER_S = 0.3f;

// ---------------- Start and stop ----------------

const bool AUTO_START = true;           // start when the robot is held upright
const float AUTO_ANGLE = 5.0f;          // deg
const float AUTO_RATE = 40.0f;          // deg/s
const unsigned long AUTO_HOLD_MS = 500;
const float RESTART_LEAN = 20.0f;       // deg, needed after a stop before restarting

const float FALL_ANGLE = 35.0f;         // deg
const unsigned long FULL_POWER_MS = 1000;

const float START_LIMIT = 5.0f;         // deg, for the g and h commands
const unsigned long COUNTDOWN_MS = 3000;

// Hand check (wheels in the air)
const float HAND_DEAD_ZONE = 3.0f;      // deg
const float HAND_PWM = 100.0f;
const float HAND_MAX_TILT = 45.0f;      // deg
const unsigned long HAND_MS = 60000;

// ---------------- Wi-Fi telemetry (viewer/SelfBalance.py) ----------------

#define ENABLE_TELEMETRY 1              // 0 = no Wi-Fi at all, saves battery

const char WIFI_NAME[] = "BalanceRobot";
const char WIFI_PASSWORD[] = "balance123";  // of the robot's own network, 8 characters or more
const int TELEMETRY_PORT = 4210;
const int TELEMETRY_MS = 40;            // 25 packets per second
