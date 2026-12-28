// Wi-Fi telemetry for viewer/SelfBalance.py.
// The robot opens its own Wi-Fi network and answers whoever sent the last "hello".
// It only sends data: nothing received over Wi-Fi can move the robot.

#if ENABLE_TELEMETRY

#include <WiFi.h>
#include <WiFiUdp.h>

float rollAngle = 0;                    // deg, positive = leaning to the right
float yawAngle = 0;                     // deg, positive = turning left, drifts slowly
float yawBias = 0;                      // deg/s

// Only for the 3D view, not used for balancing
void updateViewAngles(const Sample &s, float rate, float dt)
{
    static float smoothGz = 0;

    float fromAcc = atan2f(s.ay, s.az - cal.accZOffset) * RAD_TO_DEG;
    rollAngle += constrain(dt / 0.3f, 0.0f, 1.0f) * (fromAcc - rollAngle);

    // Learn the gyro bias while the robot is standing still with the motors off
    smoothGz += constrain(dt / 0.2f, 0.0f, 1.0f) * (s.gz - smoothGz);
    if (mode == OFF && fabsf(s.gz - smoothGz) < 1.0f && fabsf(rate) < 2.0f)
    {
        yawBias += constrain(dt / 0.5f, 0.0f, 1.0f) * (smoothGz - yawBias);
    }
    else
    {
        yawAngle += (s.gz - yawBias) * dt;
    }
}

// Runs on the other CPU core, so a slow network cannot delay the balancing
void telemetryTask(void *)
{
    WiFiUDP udp;
    IPAddress viewer;
    uint16_t viewerPort = 0;
    unsigned long lastHelloMs = 0;

    udp.begin(TELEMETRY_PORT);
    while (true)
    {
        if (udp.parsePacket() > 0)
        {
            viewer = udp.remoteIP();
            viewerPort = udp.remotePort();
            lastHelloMs = millis();
            udp.clear();
        }

        if (viewerPort != 0 && millis() - lastHelloMs < 3000)
        {
            char packet[80];
            snprintf(packet, sizeof(packet), "X:%.2f,Y:%.2f,Z:%.2f,OUT:%.0f,MODE:%d",
                     rollAngle, tilt, yawAngle, output, (int)mode);
            udp.beginPacket(viewer, viewerPort);
            udp.print(packet);
            udp.endPacket();
        }
        vTaskDelay(pdMS_TO_TICKS(TELEMETRY_MS));
    }
}

void startTelemetry()
{
    WiFi.persistent(false);
    WiFi.mode(WIFI_AP);
    if (!WiFi.softAP(WIFI_NAME, WIFI_PASSWORD))
    {
        Serial.println("Wi-Fi failed to start. Balancing works without it.");
        return;
    }
    WiFi.setTxPower(WIFI_POWER_8_5dBm);     // lower current peaks, enough for one room
    xTaskCreatePinnedToCore(telemetryTask, "telemetry", 4096, nullptr, 1, nullptr, 0);
    Serial.printf("Wi-Fi network \"%s\", address %s\n", WIFI_NAME, WiFi.softAPIP().toString().c_str());
}

#else

void updateViewAngles(const Sample &, float, float) {}
void startTelemetry() {}

#endif
