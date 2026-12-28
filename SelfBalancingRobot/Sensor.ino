// MPU6050, read directly over I2C so that every failed read is detected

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
    filterReady = false;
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
    int16_t gz = (int16_t)((b[12] << 8) | b[13]);

    // All-zero acceleration means the sensor reset and went back to sleep
    if (ax == 0 && ay == 0 && az == 0) return false;

    s.ax = ax / ACC_LSB_PER_G;
    s.ay = ay / ACC_LSB_PER_G;
    s.az = az / ACC_LSB_PER_G;
    s.gy = gy / GYRO_LSB_PER_DPS;
    s.gz = gz / GYRO_LSB_PER_DPS;
    return true;
}
