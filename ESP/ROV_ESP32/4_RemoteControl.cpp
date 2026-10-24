#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// 连续串口控制协议：
// C,surge,sway,yaw,heave\n
// 四个控制量范围均为 -1000..1000。
// surge +前进；sway +右移；yaw +顺时针；heave +上升。

struct ThrusterConfig {
  uint8_t channel;
  uint16_t neutralUs;
  int8_t direction;
};

// S1-S6 对应 PCA9685 通道 8-13。
// 中位来自实测，方向来自第三阶段验证。
static const ThrusterConfig THRUSTERS[] = {
    {8, 1650, +1},  // T1 左前
    {9, 1646, -1},  // T2 右前 (Pooltest 2026-10-24: umgedreht)
    {10, 1636, +1}, // T3 左后 (Pooltest 2026-10-25: umgedreht, vorher drehte das ROV)
    {11, 1641, +1}, // T4 右后 (Pooltest 2026-10-24: umgedreht)
    {13, 1646, +1}, // T5 上层左 (S6, swapped; Pooltest 2026-10-24: auf/ab vertauscht)
    {12, 1641, -1}, // T6 上层右 (S5, swapped; Pooltest 2026-10-24: auf/ab vertauscht)
};

static const uint8_t THRUSTER_COUNT =
    sizeof(THRUSTERS) / sizeof(THRUSTERS[0]);
static const int16_t CONTROL_LIMIT = 1000;
static const uint16_t MAX_OFFSET_US = 150;
static const uint16_t MIN_PULSE_US = 1100;
static const uint16_t MAX_PULSE_US = 1900;
static const unsigned long COMMAND_TIMEOUT_MS = 500;

Adafruit_PWMServoDriver pca9685(0x40);

static uint16_t currentPulseUs[THRUSTER_COUNT];
static int16_t currentControl[4] = {0, 0, 0, 0};
static unsigned long lastCommandMs = 0;
static bool controlActive = false;

// PCA9685最终使用tick；其余配置和控制均使用微秒。
static uint16_t usToTicks(uint16_t pulseUs) {
  return (uint16_t)(((uint32_t)pulseUs * 4096UL + 10000UL) / 20000UL);
}

static void setThruster(uint8_t index, uint16_t pulseUs) {
  pulseUs = constrain(pulseUs, MIN_PULSE_US, MAX_PULSE_US);
  currentPulseUs[index] = pulseUs;
  pca9685.setPWM(THRUSTERS[index].channel, 0, usToTicks(pulseUs));
}

static void stopAll() {
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    setThruster(i, THRUSTERS[i].neutralUs);
  }
  for (uint8_t i = 0; i < 4; i++) {
    currentControl[i] = 0;
  }
}

static int16_t clampControl(int value) {
  return (int16_t)constrain(value, -CONTROL_LIMIT, CONTROL_LIMIT);
}

static void applyControl(int surge, int sway, int yaw, int heave) {
  surge = clampControl(surge);
  sway = clampControl(sway);
  yaw = clampControl(yaw);
  heave = clampControl(heave);

  // 逻辑混控与第三阶段动作表一致；电机方向在最终输出时统一修正。
  int32_t logical[6] = {
      surge + sway + yaw,
      surge - sway - yaw,
      surge - sway + yaw,
      surge + sway - yaw,
      heave,
      heave,
  };

  // 多轴叠加时整体归一化，保留运动比例并避免超过最大输出。
  int32_t maxMagnitude = CONTROL_LIMIT;
  for (uint8_t i = 0; i < 4; i++) {
    int32_t magnitude = (logical[i] >= 0) ? logical[i] : -logical[i];
    if (magnitude > maxMagnitude) {
      maxMagnitude = magnitude;
    }
  }

  for (uint8_t i = 0; i < 4; i++) {
    logical[i] = logical[i] * CONTROL_LIMIT / maxMagnitude;
  }

  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    int32_t offsetUs =
        logical[i] * THRUSTERS[i].direction * MAX_OFFSET_US /
        CONTROL_LIMIT;
    int32_t pulseUs = (int32_t)THRUSTERS[i].neutralUs + offsetUs;
    setThruster(i, (uint16_t)pulseUs);
  }

  currentControl[0] = surge;
  currentControl[1] = sway;
  currentControl[2] = yaw;
  currentControl[3] = heave;
}

static void printStatus() {
  Serial.printf("CTRL surge=%d sway=%d yaw=%d heave=%d | PWM",
                currentControl[0], currentControl[1],
                currentControl[2], currentControl[3]);
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    Serial.printf(" T%u=%uus", i + 1, currentPulseUs[i]);
  }
  Serial.println();
}

static void handleCommand(String command) {
  command.trim();
  if (command.length() == 0) {
    return;
  }

  if (command.equalsIgnoreCase("STOP") || command == "0") {
    stopAll();
    controlActive = false;
    Serial.println("OK STOP");
    return;
  }

  if (command.equalsIgnoreCase("STATUS")) {
    printStatus();
    return;
  }

  int surge;
  int sway;
  int yaw;
  int heave;
  if (sscanf(command.c_str(), "C,%d,%d,%d,%d",
             &surge, &sway, &yaw, &heave) == 4) {
    applyControl(surge, sway, yaw, heave);
    lastCommandMs = millis();
    controlActive = true;
    return;
  }

  Serial.printf("ERR command: %s\n", command.c_str());
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  Wire.begin(21, 22);

  pca9685.begin();
  pca9685.setPWMFreq(50);
  delay(10);

  // 上电保持各自中位，等待六个电调完成解锁。
  stopAll();
  delay(2000);

  Serial.println("READY");
  Serial.println("Protocol: C,surge,sway,yaw,heave");
  Serial.println("Range: -1000..1000; timeout: 500ms; STOP; STATUS");
}

void loop() {
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    handleCommand(command);
  }

  if (controlActive &&
      (unsigned long)(millis() - lastCommandMs) > COMMAND_TIMEOUT_MS) {
    stopAll();
    controlActive = false;
    Serial.println("TIMEOUT STOP");
  }
}
