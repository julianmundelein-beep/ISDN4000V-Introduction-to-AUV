#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// 只标定 T1：S1 对应 PCA9685 通道 8-13 for T1 - T6。
static const uint8_t T1_CHANNEL = 12; //change T1_CHANNEL to test S1-S6
static const uint16_t INITIAL_NEUTRAL_TICKS = 320;
static const uint16_t MIN_CALIBRATION_TICKS = 280;
static const uint16_t MAX_CALIBRATION_TICKS = 360;

Adafruit_PWMServoDriver pca9685(0x40);

static uint16_t neutralTicks = INITIAL_NEUTRAL_TICKS;

static void applyNeutral() {
  pca9685.setPWM(T1_CHANNEL, 0, neutralTicks);
}

static void printCalibration() {
  Serial.printf("T1: S1 / channel %u = %u ticks\n",
                T1_CHANNEL, neutralTicks);
}

static void adjustSelected(int8_t delta) {
  int32_t next = (int32_t)neutralTicks + delta;
  if (next >= MIN_CALIBRATION_TICKS &&
      next <= MAX_CALIBRATION_TICKS) {
    neutralTicks = (uint16_t)next;
    applyNeutral();
  }
  printCalibration();
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  pca9685.begin();
  pca9685.setPWMFreq(50);
  delay(10);

  // 只给 T1 输出 324 tick，等待电调解锁。
  applyNeutral();
  delay(2000);

  Serial.println("T1 neutral tick calibration ready:");
  Serial.println("  + = increase T1 neutral by 1 tick");
  Serial.println("  - = decrease T1 neutral by 1 tick");
  Serial.println("  p = print current value");
  Serial.println("Adjust slowly until T1 is completely still.");
  printCalibration();
}

void loop() {
  if (Serial.available() == 0) {
    return;
  }

  char command = Serial.read();
  if (command == '+') {
    adjustSelected(1);
  } else if (command == '-') {
    adjustSelected(-1);
  } else if (command == 'p' || command == 'P') {
    printCalibration();
  }
}
