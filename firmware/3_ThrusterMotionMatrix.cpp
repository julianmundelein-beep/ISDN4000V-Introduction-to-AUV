#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

// 阶段3：验证六台推进器组合后的整机运动方向。
// 俯视图上方为船头；S1-S6 对应 PCA9685 通道 8-13。
struct ThrusterConfig {
  uint8_t channel;
  uint16_t neutralUs;
  int8_t direction;
  const char *position;
};

static ThrusterConfig THRUSTERS[] = {
    {8, 1650, +1, "T1 front-left"},   // 标定中位 338 tick
    {9, 1646, -1, "T2 front-right"},  // 标定中位 337 tick
    {10, 1636, +1, "T3 rear-left"},   // 标定中位 335 tick
    {11, 1641, +1, "T4 rear-right"},  // 标定中位 336 tick
    {13, 1646, +1, "T5 upper-left"},  // 标定中位 337 tick (S6, swapped)
    {12, 1641, -1, "T6 upper-right"}, // 标定中位 336 tick (S5, swapped)
};

static const uint8_t THRUSTER_COUNT =
    sizeof(THRUSTERS) / sizeof(THRUSTERS[0]);
// 阶段3提高测试推力，便于观察整机运动方向。
// 各路约在 1450-1760us，仍处于旧配置 1100-1900us 的范围内。
static const uint16_t TEST_OFFSET_US = 150;
static const unsigned long TEST_DURATION_MS = 2000;

struct MotionProfile {
  const char *command;
  const char *name;
  int8_t mix[6];
};

// 这里只描述“逻辑动作”，不包含电机接线/安装方向。
// 最终输出 = neutral + mix × direction × 70us。
// 因此某台电机方向错误时只需要修改它自己的 direction。
static const MotionProfile MOTIONS[] = {
    {"F", "FORWARD",   {+1, +1, +1, +1,  0,  0}},
    {"B", "BACKWARD",  {-1, -1, -1, -1,  0,  0}},
    {"L", "LEFT",      {-1, +1, +1, -1,  0,  0}},
    {"R", "RIGHT",     {+1, -1, -1, +1,  0,  0}},
    {"Q", "YAW LEFT",  {-1, +1, -1, +1,  0,  0}},
    {"E", "YAW RIGHT", {+1, -1, +1, -1,  0,  0}},
    {"U", "UP",        { 0,  0,  0,  0, +1, +1}},
    {"D", "DOWN",      { 0,  0,  0,  0, -1, -1}},
};

static const uint8_t MOTION_COUNT =
    sizeof(MOTIONS) / sizeof(MOTIONS[0]);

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

static void applyMotion(const MotionProfile &motion) {
  Serial.printf("%s PWM:", motion.name);
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    int32_t pulse =
        (int32_t)THRUSTERS[i].neutralUs +
        (int32_t)motion.mix[i] *
            THRUSTERS[i].direction * TEST_OFFSET_US;
    setThruster(i, (uint16_t)pulse);
    Serial.printf(" T%u=%ldus", i + 1, (long)pulse);
  }
  Serial.println();
}

static unsigned long stopAtMs = 0;
static int8_t runningMotion = -1;

static void printDirections() {
  Serial.print("direction = [");
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    Serial.printf("%+d%s", THRUSTERS[i].direction,
                  (i + 1 < THRUSTER_COUNT) ? ", " : "");
  }
  Serial.println("]");
}

static void printHelp() {
  Serial.println("Stage 3 whole-robot motion test:");
  Serial.println("  F = forward     B = backward");
  Serial.println("  L = left        R = right");
  Serial.println("  Q = yaw left    E = yaw right");
  Serial.println("  U = up          D = down");
  Serial.println("  S or STOP = stop all");
  Serial.println("  I1 .. I6 = invert only that thruster direction");
  Serial.println("  P = print current direction array");
  Serial.println("Each motion runs for 2 seconds, then stops automatically.");
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(50);
  Wire.begin(21, 22);

  pca9685.begin();
  pca9685.setPWMFreq(50);
  delay(10);

  // 每台电调使用各自标定的中位完成解锁。
  stopAll();
  delay(2000);

  printHelp();
  printDirections();
}

void loop() {
  if (Serial.available() > 0) {
    String command = Serial.readStringUntil('\n');
    command.trim();
    command.toUpperCase();

    int8_t motionIndex = -1;
    for (uint8_t i = 0; i < MOTION_COUNT; i++) {
      if (command == MOTIONS[i].command) {
        motionIndex = i;
        break;
      }
    }

    if (command.length() == 2 &&
        command[0] == 'I' &&
        command[1] >= '1' && command[1] <= '6') {
      uint8_t index = command[1] - '1';
      stopAll();
      runningMotion = -1;
      stopAtMs = 0;
      THRUSTERS[index].direction *= -1;
      Serial.printf("INVERT T%u -> %+d\n",
                    index + 1, THRUSTERS[index].direction);
      printDirections();
    } else if (motionIndex >= 0) {
      stopAll();
      applyMotion(MOTIONS[motionIndex]);
      runningMotion = motionIndex;
      stopAtMs = millis() + TEST_DURATION_MS;
    } else if (command == "S" || command == "STOP" || command == "0") {
      stopAll();
      runningMotion = -1;
      stopAtMs = 0;
      Serial.println("STOP ALL");
    } else if (command == "?") {
      printHelp();
    } else if (command == "P") {
      printDirections();
    } else if (command.length() > 0) {
      Serial.printf("Invalid command: %s\n", command.c_str());
      printHelp();
    }
  }

  if (stopAtMs != 0 && (long)(millis() - stopAtMs) >= 0) {
    stopAll();
    if (runningMotion >= 0) {
      Serial.printf("AUTO STOP %s\n", MOTIONS[runningMotion].name);
    }
    runningMotion = -1;
    stopAtMs = 0;
  }
}
