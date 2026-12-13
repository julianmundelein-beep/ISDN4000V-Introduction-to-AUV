#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// 阶段2：逐个验证电机编号、位置和接线通道。
// 俯视图上方为船头；S1-S6 对应 PCA9685 通道 8-13。
struct ThrusterConfig {
  uint8_t channel;
  uint16_t neutralUs;
  const char *position;
};

static const ThrusterConfig THRUSTERS[] = { //use neutral position from 1_ThrusterTrimAdjust.cpp
    {8, 1650, "T1 front-left"},   // 标定中位 338 tick
    {9, 1646, "T2 front-right"},  // 标定中位 337 tick
    {10, 1636, "T3 rear-left"},   // 标定中位 335 tick
    {11, 1641, "T4 rear-right"},  // 标定中位 336 tick
    {13, 1646, "T5 upper-left"},  // 标定中位 337 tick (S6, swapped)
    {12, 1641, "T6 upper-right"}, // 标定中位 336 tick (S5, swapped)
};

static const uint8_t THRUSTER_COUNT =
    sizeof(THRUSTERS) / sizeof(THRUSTERS[0]);
static const uint16_t TEST_OFFSET_US = 100;
static const unsigned long TEST_DURATION_MS = 2000;

Adafruit_PWMServoDriver pca9685(0x40);

// 配置和控制统一使用微秒；只有这里转换成 PCA9685 的原生 tick。
static uint16_t usToTicks(uint16_t pulseUs) {
  return (uint16_t)(((uint32_t)pulseUs * 4096UL + 10000UL) / 20000UL);
}

static void setThruster(uint8_t index, uint16_t pulseUs) {
  pca9685.setPWM(THRUSTERS[index].channel, 0, usToTicks(pulseUs));
}

static void stopAll() {
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    setThruster(i, THRUSTERS[i].neutralUs);
  }
}

static unsigned long stopAtMs = 0;
static int8_t runningThruster = -1;

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);

  pca9685.begin();
  pca9685.setPWMFreq(50);
  delay(10);

  // 每台电调使用各自标定的中位完成解锁。
  stopAll();
  delay(2000);

  Serial.println("Stage 2 thruster mapping test ready:");
  Serial.println("  1..6 = run only T1..T6 for 2 seconds");
  Serial.println("  0    = stop all immediately");
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    Serial.printf("  T%u: S%u / ch%u / %s / neutral=%uus / test=%uus\n",
                  i + 1, THRUSTERS[i].channel - 7, THRUSTERS[i].channel,
                  THRUSTERS[i].position, THRUSTERS[i].neutralUs,
                  THRUSTERS[i].neutralUs + TEST_OFFSET_US);
  }
}

void loop() {
  if (Serial.available() > 0) {
    char command = Serial.read();

    if (command >= '1' && command <= '6') {
      uint8_t index = command - '1';

      // 每次只转一台，其他五台保持各自中位。
      stopAll();
      setThruster(index,
                  THRUSTERS[index].neutralUs + TEST_OFFSET_US);
      runningThruster = index;
      stopAtMs = millis() + TEST_DURATION_MS;

      Serial.printf("RUN T%u: %s, channel=%u, pulse=%uus\n",
                    index + 1, THRUSTERS[index].position,
                    THRUSTERS[index].channel,
                    THRUSTERS[index].neutralUs + TEST_OFFSET_US);
    } else if (command == '0') {
      stopAll();
      runningThruster = -1;
      stopAtMs = 0;
      Serial.println("STOP ALL");
    }
  }

  if (stopAtMs != 0 && (long)(millis() - stopAtMs) >= 0) {
    stopAll();
    if (runningThruster >= 0) {
      Serial.printf("AUTO STOP T%u\n", runningThruster + 1);
    }
    runningThruster = -1;
    stopAtMs = 0;
  }
}
