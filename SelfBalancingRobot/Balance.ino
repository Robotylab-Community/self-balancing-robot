// Balancing, starting and stopping

void startBalancing()
{
    integral = 0;
    wheelSpeed = 0;
    driftLean = 0;
    fullPowerMs = millis();
    mode = BALANCE;
    Serial.println("BALANCING");
}

void autoStart(float rate)
{
    if (fabsf(tilt) > RESTART_LEAN) needsLean = false;

    if (!autoArmed || !directionOk || needsLean || fabsf(tilt) > AUTO_ANGLE || fabsf(rate) > AUTO_RATE)
    {
        uprightSinceMs = millis();
    }
    else if (millis() - uprightSinceMs >= AUTO_HOLD_MS)
    {
        startBalancing();
    }
}

void balance(float rate, float dt)
{
    if (fabsf(tilt) > FALL_ANGLE) return stopMotors("the robot fell. Stand it up to restart");

    wheelSpeed += (output / MAX_PWM - wheelSpeed) * dt / SPEED_FILTER_S;
    driftLean = constrain(driftLean - driftGain * wheelSpeed * dt, -DRIFT_LIMIT, DRIFT_LIMIT);
    float error = tilt - (driftLean - speedBrake * wheelSpeed);

    // Positive error (leaning forward) gives a positive output (wheels forward)
    float raw = kp * error + integral + kd * rate;

    // Anti-windup: do not integrate further into saturation
    if (fabsf(raw) < MAX_PWM || raw * error < 0)
    {
        integral = constrain(integral + ki * error * dt, -I_LIMIT, I_LIMIT);
    }

    output = constrain(raw, -MAX_PWM, MAX_PWM);
    driveBoth(skipDeadZone(output));

    if (fabsf(raw) < MAX_PWM) fullPowerMs = millis();
    if (millis() - fullPowerMs > FULL_POWER_MS) stopMotors("full power for 1 second");
}

void stopMotors(const char *reason, bool lockAuto)
{
    driveBoth(0);
    mode = OFF;
    output = 0;
    integral = 0;
    if (lockAuto) autoArmed = false;
    needsLean = true;
    uprightSinceMs = millis();
    Serial.printf("STOPPED: %s\n", reason);
}

void handCheck()
{
    if (fabsf(tilt) > HAND_MAX_TILT) return stopMotors("lean too large");
    if (millis() - modeMs > HAND_MS) return stopMotors("60 seconds finished");

    float target = 0;
    if (tilt > HAND_DEAD_ZONE) target = HAND_PWM;
    if (tilt < -HAND_DEAD_ZONE) target = -HAND_PWM;
    output += constrain(target - output, -5.0f, 5.0f);
    driveBoth((int)output);
}
