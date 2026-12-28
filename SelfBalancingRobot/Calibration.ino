// Values kept in flash, and the BOOT button calibration

bool loadSettings()
{
    Preferences prefs;
    if (!prefs.begin("balance", true)) return false;
    bool ok = prefs.getBytesLength("cal") == sizeof(cal) &&
              prefs.getBytes("cal", &cal, sizeof(cal)) == sizeof(cal);
    directionOk = prefs.getBool("dirOk", true);
    prefs.end();
    return ok && isfinite(cal.gyroBiasY) && isfinite(cal.accZOffset) && isfinite(cal.zeroAngle);
}

void saveDirection(bool ok)
{
    Preferences prefs;
    bool saved = prefs.begin("balance", false) && prefs.putBool("dirOk", ok) > 0;
    prefs.end();
    directionOk = ok && saved;
    Serial.println(directionOk ? "Direction confirmed. g is unlocked." : "Direction not confirmed. g is locked.");
}

// Saves a new zero angle and gyro bias; the Z offset is kept.
bool measureBalancePoint()
{
    const int N = 400;
    double angleSum = 0, angleSquares = 0, rateSum = 0;
    float rateMin = 1e6f, rateMax = -1e6f;

    for (int i = 0; i < N; i++)
    {
        Sample s;
        if (!readSample(s)) return false;
        float z = s.az - cal.accZOffset;
        float a = atan2f(-s.ax, sqrtf(s.ay * s.ay + z * z)) * RAD_TO_DEG;
        angleSum += a;
        angleSquares += (double)a * a;
        rateSum += s.gy;
        rateMin = min(rateMin, s.gy);
        rateMax = max(rateMax, s.gy);
        delay(5);
    }

    float mean = angleSum / N;
    float spread = sqrt(max(0.0, angleSquares / N - (angleSum / N) * (angleSum / N)));
    Serial.printf("angle=%.2f (old %.2f) spread=%.2f gyro range=%.1f\n",
                  mean, cal.zeroAngle, spread, rateMax - rateMin);
    if (spread > 0.6f || rateMax - rateMin > 12.0f || fabsf(mean) > 20.0f) return false;

    Calibration c = cal;
    c.zeroAngle = mean;
    c.gyroBiasY = rateSum / N;

    Preferences prefs;
    bool ok = prefs.begin("balance", false) && prefs.putBytes("cal", &c, sizeof(c)) == sizeof(c);
    prefs.end();
    if (ok)
    {
        cal = c;
        trim = 0;
    }
    return ok;
}

void checkBootButton()
{
    if (digitalRead(BOOT_BUTTON) == HIGH) return;
    delay(30);
    if (digitalRead(BOOT_BUTTON) == HIGH) return;

    stopMotors("BOOT pressed: hold the robot at its balance point");
    blinkFast(5000);
    digitalWrite(LED_PIN, HIGH);
    if (measureBalancePoint())
    {
        Serial.println("BALANCE POINT SAVED");
        digitalWrite(LED_PIN, LOW);
        delay(1000);
    }
    else
    {
        Serial.println("NOT SAVED: the robot moved. Press BOOT again.");
        blinkFast(3000);
    }
    filterReady = false;
    previousUs = micros();
}
