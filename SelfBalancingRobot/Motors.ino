// TB6612FNG motor driver

void setupMotor(const Motor &m)
{
    pinMode(m.in1, OUTPUT);
    pinMode(m.in2, OUTPUT);
    digitalWrite(m.in1, LOW);
    digitalWrite(m.in2, LOW);
    if (!ledcAttach(m.pwm, PWM_FREQ, PWM_BITS))
    {
        Serial.println("ERROR: PWM setup failed");
        while (true) delay(1000);
    }
    ledcWrite(m.pwm, 0);
}

// value: -255..255, positive = robot forward
void drive(const Motor &m, int value)
{
    if (m.invert) value = -value;
    digitalWrite(m.in1, value > 0 ? HIGH : LOW);
    digitalWrite(m.in2, value < 0 ? HIGH : LOW);
    ledcWrite(m.pwm, abs(value));
}

void driveBoth(int value)
{
    drive(MOTOR_A, value);
    drive(MOTOR_B, value);
}

// Skips the range where the motors hum without turning.
// The jump fades in over the first few units, so it does not chatter at zero.
int skipDeadZone(float value)
{
    float size = min(fabsf(value), MAX_PWM);
    float pwm = minPwm * min(size / 5.0f, 1.0f) + size * (MAX_PWM - minPwm) / MAX_PWM;
    return (int)(value < 0 ? -pwm : pwm);
}
