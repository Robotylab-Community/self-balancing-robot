// Serial Monitor commands

void showSettings()
{
    Serial.printf("Kp=%.2f Ki=%.2f Kd=%.2f minPWM=%.0f trim=%.2f brake=%.2f drift=%.2f direction=%s\n",
                  kp, ki, kd, minPwm, trim, speedBrake, driftGain, directionOk ? "confirmed" : "NOT confirmed");
}

void setValue(float &target, float low, float high)
{
    char *end;
    float value = strtof(line + 1, &end);
    if (end == line + 1 || !isfinite(value) || value < low || value > high)
    {
        Serial.printf("Ignored. Write a number from %.1f to %.1f after the letter.\n", low, high);
        return;
    }
    target = value;
    showSettings();
}

void runCommand()
{
    switch (line[0])
    {
        case 'x': stopMotors("by command", true); break;
        case 's': showSettings(); break;
        case 'p': setValue(kp, 0, 100); break;
        case 'i': integral = 0; setValue(ki, 0, 300); break;
        case 'd': setValue(kd, 0, 10); break;
        case 'm': setValue(minPwm, 0, 120); break;
        case 't': setValue(trim, -10, 10); break;
        case 'v': setValue(speedBrake, 0, 5); break;
        case 'b': driftLean = 0; setValue(driftGain, 0, 5); break;
        case 'y':
        case 'n':
            if (mode != OFF) stopMotors("by command", true);
            saveDirection(line[0] == 'y');
            break;
        case 'h':
            if (mode != OFF) break;
            if (!filterReady || fabsf(tilt) > START_LIMIT)
            {
                Serial.printf("REFUSED: hold the robot upright first (Tilt=%.1f)\n", tilt);
                break;
            }
            mode = HAND;
            modeMs = millis();
            Serial.println("HAND CHECK: wheels in the air. Lean slowly forward and backward.");
            break;
        case 'g':
            if (mode != OFF) break;
            if (!directionOk)
            {
                Serial.println("REFUSED: the direction is locked. Check it with h, then send y.");
                break;
            }
            mode = COUNTDOWN;
            modeMs = millis();
            Serial.println("Hold the robot upright on the floor. Starting in 3 seconds...");
            break;
        default: Serial.println("Unknown command."); break;
    }
}

void readCommands()
{
    while (Serial.available())
    {
        char c = Serial.read();
        lastCharMs = millis();
        if (c == '\n' || c == '\r')
        {
            if (lineLength > 0)
            {
                line[lineLength] = 0;
                lineLength = 0;
                runCommand();
            }
        }
        else if (lineLength < (int)sizeof(line) - 1)
        {
            line[lineLength++] = c;
        }
    }

    // Also works when the Serial Monitor is set to "No Line Ending"
    if (lineLength > 0 && millis() - lastCharMs > 100)
    {
        line[lineLength] = 0;
        lineLength = 0;
        runCommand();
    }
}
