#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// Step 1: test 1 output channel of PCA9685
// S1-S8 on the board corresponds to PCA9685 channels 8-15。
static const uint8_t TEST_CHANNEL = 10; //change to each channel to test S1-S8
static const uint16_t NEUTRAL_US = 1580;
static const uint16_t FORWARD_US = 1650;
static const uint16_t REVERSE_US = 1510;
static const unsigned long RUN_TIMEOUT_MS = 2000;

Adafruit_PWMServoDriver pca9685(0x40);

static uint16_t usToTicks(uint16_t pulse_us) {
  return (uint16_t)(((uint32_t)pulse_us * 4096UL + 10000UL) / 20000UL);
}

static void setPulse(uint16_t pulse_us) {
  pca9685.setPWM(TEST_CHANNEL, 0, usToTicks(pulse_us));
  Serial.printf("S1 channel %u -> %u us (%u ticks)\n",
                TEST_CHANNEL, pulse_us, usToTicks(pulse_us));
}

static unsigned long stopAtMs = 0;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  pca9685.begin();
  pca9685.setPWMFreq(50);
  delay(10);

  // 上电先输出中位，让电调完成解锁。
  setPulse(NEUTRAL_US);
  delay(2000);

  Serial.println("Single-thruster test ready:");
  Serial.println("  f = forward 1650 us for 2 s");
  Serial.println("  r = reverse 1510 us for 2 s");
  Serial.println("  n = neutral 1580 us");
}

void loop() {
  if (Serial.available() > 0) { //read command from serial: F/R/N
    char command = Serial.read();

    if (command == 'f' || command == 'F') {
      setPulse(FORWARD_US);
      stopAtMs = millis() + RUN_TIMEOUT_MS;
    } else if (command == 'r' || command == 'R') {
      setPulse(REVERSE_US);
      stopAtMs = millis() + RUN_TIMEOUT_MS;
    } else if (command == 'n' || command == 'N') {
      setPulse(NEUTRAL_US);
      stopAtMs = 0;
    }
  }

  if (stopAtMs != 0 && (long)(millis() - stopAtMs) >= 0) {
    setPulse(NEUTRAL_US);
    stopAtMs = 0;
  }
}
