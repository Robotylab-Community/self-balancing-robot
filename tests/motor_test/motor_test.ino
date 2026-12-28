// Motor test. LIFT THE WHEELS OFF THE GROUND.
//
// Nothing moves at power-on. Each command runs for 2 seconds, then stops.
//
// Serial Monitor commands (115200 baud):
//   1 = motor A forward     2 = motor A backward
//   3 = motor B forward     4 = motor B backward
//   5 = both forward        6 = both backward
//   + = faster    - = slower    x = stop now
//   a = slow ramp of motor A    b = slow ramp of motor B
//       (send x when the wheel starts turning, to find the minimum PWM)

#include <Arduino.h>

struct Motor
{
    const char *name;
    int pwm, in1, in2;
    bool invert;
};

// Same values as MOTOR_A_INVERT / MOTOR_B_INVERT in SelfBalancingRobot/Config.h
const Motor MOTOR_A = {"A", 27, 18, 21, true};
const Motor MOTOR_B = {"B", 32, 25, 14, true};

const int PWM_FREQ = 20000;
const int PWM_BITS = 8;

const int START_SPEED = 90;
const int SPEED_STEP = 20;
const int MIN_SPEED = 30;
const int MAX_SPEED = 180;              // about 6 V average from a full 8.4 V pack
const unsigned long RUN_MS = 2000;

const int RAMP_START = 20;
const int RAMP_STEP = 5;
const unsigned long RAMP_STEP_MS = 500;

int speedPwm = START_SPEED;
bool running = false;
unsigned long runStartMs = 0;

const Motor *rampMotor = nullptr;
int rampPwm = 0;
unsigned long rampStepMs = 0;

// command: -255..255, positive = robot forward
void drive(const Motor &m, int command)
{
    command = constrain(command, -MAX_SPEED, MAX_SPEED);
    if (m.invert) command = -command;

    digitalWrite(m.in1, command > 0 ? HIGH : LOW);
    digitalWrite(m.in2, command < 0 ? HIGH : LOW);
    ledcWrite(m.pwm, abs(command));
}

void stopAll()
{
    drive(MOTOR_A, 0);
    drive(MOTOR_B, 0);
    running = false;
    rampMotor = nullptr;
}

void run(const char *label, int a, int b)
{
    stopAll();
    delay(300);                         // let the wheels stop before reversing
    Serial.printf("RUN: %s, PWM=%d\n", label, speedPwm);
    drive(MOTOR_A, a * speedPwm);
    drive(MOTOR_B, b * speedPwm);
    running = true;
    runStartMs = millis();
}

void startRamp(const Motor &m)
{
    stopAll();
    delay(300);
    Serial.printf("RAMP: motor %s forward. Send x when the wheel starts turning.\n", m.name);
    rampPwm = RAMP_START;
    rampMotor = &m;
    rampStepMs = millis();
    drive(m, rampPwm);
}

void changeSpeed(int delta)
{
    speedPwm = constrain(speedPwm + delta, MIN_SPEED, MAX_SPEED);
    Serial.printf("Speed set to PWM=%d (used by the next command)\n", speedPwm);
}

void printHelp()
{
    Serial.println("1/2 = A fwd/back | 3/4 = B fwd/back | 5/6 = both fwd/back");
    Serial.println("+/- = speed | a/b = ramp A/B | x = stop");
}

void setupMotor(const Motor &m)
{
    pinMode(m.in1, OUTPUT);
    pinMode(m.in2, OUTPUT);
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, LOW);
#if ESP_ARDUINO_VERSION_MAJOR < 3
#error "This sketch needs ESP32 Arduino core 3.x"
#endif
    if (!ledcAttach(m.pwm, PWM_FREQ, PWM_BITS))
    {
        Serial.printf("ERROR: PWM setup failed for motor %s\n", m.name);
        while (true) delay(1000);
    }
    ledcWrite(m.pwm, 0);
}

void setup()
{
    Serial.begin(115200);
    setupMotor(MOTOR_A);
    setupMotor(MOTOR_B);
    delay(1000);

    Serial.println("\n===== MOTOR TEST =====");
    Serial.println("LIFT THE WHEELS OFF THE GROUND. Nothing moves until you send a command.");
    printHelp();
}

void loop()
{
    while (Serial.available())
    {
        switch (Serial.read())
        {
            case '1': run("motor A FORWARD", 1, 0); break;
            case '2': run("motor A BACKWARD", -1, 0); break;
            case '3': run("motor B FORWARD", 0, 1); break;
            case '4': run("motor B BACKWARD", 0, -1); break;
            case '5': run("both FORWARD", 1, 1); break;
            case '6': run("both BACKWARD", -1, -1); break;
            case '+': changeSpeed(SPEED_STEP); break;
            case '-': changeSpeed(-SPEED_STEP); break;
            case 'a': startRamp(MOTOR_A); break;
            case 'b': startRamp(MOTOR_B); break;
            case 'x':
                if (rampMotor) Serial.printf("Motor %s ramp stopped at PWM=%d\n", rampMotor->name, rampPwm);
                stopAll();
                Serial.println("STOP");
                break;
            default: break;             // ignore line endings
        }
    }

    if (running && millis() - runStartMs >= RUN_MS)
    {
        stopAll();
        Serial.println("STOP (finished)");
    }

    if (rampMotor && millis() - rampStepMs >= RAMP_STEP_MS)
    {
        rampStepMs = millis();
        rampPwm += RAMP_STEP;
        if (rampPwm > MAX_SPEED)
        {
            stopAll();
            Serial.println("STOP (ramp reached the limit)");
        }
        else
        {
            drive(*rampMotor, rampPwm);
            Serial.printf("PWM=%d\n", rampPwm);
        }
    }
}
