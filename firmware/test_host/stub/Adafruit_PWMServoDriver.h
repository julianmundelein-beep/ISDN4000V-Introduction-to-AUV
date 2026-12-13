#pragma once
#include "Arduino.h"
class Adafruit_PWMServoDriver {
 public:
  explicit Adafruit_PWMServoDriver(uint8_t = 0x40) {}
  void begin() {}
  void setPWMFreq(float) {}
  void setPWM(uint8_t channel, uint16_t, uint16_t off) { stub::pwmTicks[channel] = off; }
};
