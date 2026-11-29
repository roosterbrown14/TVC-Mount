// Minimal BMI088 driver over I2C (register map from the Bosch BMI088 datasheet, rev. 1.x).
// Accelerometer: +/-12 g, 400 Hz ODR, normal filter. Gyro: +/-1000 deg/s, 400 Hz ODR, 47 Hz filter.
#pragma once
#include <Arduino.h>
#include <Wire.h>

class BMI088 {
 public:
  uint8_t acc_addr = 0, gyr_addr = 0;

  bool begin(TwoWire &w = Wire) {
    wire_ = &w;
    for (uint8_t a : {0x18, 0x19}) {
      read8(a, 0x00);                                   // first access after power-up switches the accel to I2C
      if (read8(a, 0x00) == 0x1E) { acc_addr = a; break; }
    }
    for (uint8_t a : {0x68, 0x69})
      if (read8(a, 0x00) == 0x0F) { gyr_addr = a; break; }
    if (!acc_addr || !gyr_addr) return false;
    write8(acc_addr, 0x7E, 0xB6); delay(2);             // ACC_SOFTRESET
    read8(acc_addr, 0x00);
    write8(acc_addr, 0x7D, 0x04); delay(50);            // ACC_PWR_CTRL: accelerometer on
    write8(acc_addr, 0x7C, 0x00); delay(5);             // ACC_PWR_CONF: active mode
    write8(acc_addr, 0x41, 0x02);                       // ACC_RANGE: +/-12 g
    write8(acc_addr, 0x40, 0xAA);                       // ACC_CONF: normal filter, 400 Hz
    write8(gyr_addr, 0x14, 0xB6); delay(30);            // GYRO_SOFTRESET
    write8(gyr_addr, 0x0F, 0x01);                       // GYRO_RANGE: +/-1000 deg/s
    write8(gyr_addr, 0x10, 0x03);                       // GYRO_BANDWIDTH: 400 Hz ODR, 47 Hz filter
    write8(gyr_addr, 0x11, 0x00);                       // GYRO_LPM1: normal mode
    delay(10);
    return true;
  }

  // accelerometer in g, body frame of the breakout
  void readAccel(float &ax, float &ay, float &az) {
    int16_t r[3];
    readVec(acc_addr, 0x12, r);
    const float s = 12.0f / 32768.0f;
    ax = r[0] * s; ay = r[1] * s; az = r[2] * s;
  }

  // gyro in rad/s
  void readGyro(float &gx, float &gy, float &gz) {
    int16_t r[3];
    readVec(gyr_addr, 0x02, r);
    const float s = 1000.0f / 32768.0f * DEG_TO_RAD;
    gx = r[0] * s; gy = r[1] * s; gz = r[2] * s;
  }

 private:
  TwoWire *wire_ = nullptr;

  void write8(uint8_t a, uint8_t reg, uint8_t v) {
    wire_->beginTransmission(a); wire_->write(reg); wire_->write(v); wire_->endTransmission();
  }
  uint8_t read8(uint8_t a, uint8_t reg) {
    wire_->beginTransmission(a); wire_->write(reg);
    if (wire_->endTransmission(false) != 0) return 0xFF;
    // (The accelerometer's extra dummy byte applies to SPI only; I2C reads return the register directly.)
    wire_->requestFrom(a, (uint8_t)1);
    return wire_->available() ? wire_->read() : 0xFF;
  }
  void readVec(uint8_t a, uint8_t reg, int16_t out[3]) {
    wire_->beginTransmission(a); wire_->write(reg); wire_->endTransmission(false);
    wire_->requestFrom(a, (uint8_t)6);
    uint8_t b[6] = {0};
    for (int i = 0; i < 6 && wire_->available(); i++) b[i] = wire_->read();
    for (int i = 0; i < 3; i++) out[i] = (int16_t)(b[2 * i] | (b[2 * i + 1] << 8));
  }
};
