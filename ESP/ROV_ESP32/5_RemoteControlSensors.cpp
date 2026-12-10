#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <MS5837.h>
#include <Preferences.h>

// Stage 5 = Stage 4 (Remote Control) + Sensorauslesung (MS5837, MPU6050).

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
// direction ist zur Laufzeit per DIR-Befehl aenderbar (im Flash gespeichert).
static ThrusterConfig THRUSTERS[] = {
    // Pooltest 2026-12-09 nach der Neuverkabelung: seitwaerts und drehen waren
    // gespiegelt, vorwaerts stimmte -> links/rechts liegen jetzt auf getauschten
    // Kanaelen. Neutralwert und Richtung gehoeren zum ESC am Kanal und wandern mit.
    {9, 1646, -1},  // T1 左前 (S2)
    {8, 1650, +1},  // T2 右前 (S1)
    {11, 1641, +1}, // T3 左后 (S4)
    {10, 1636, +1}, // T4 右后 (S3)
    {13, 1646, +1}, // T5 上层左 (S6, swapped; Pooltest 2026-10-24: auf/ab vertauscht)
    {12, 1641, -1}, // T6 上层右 (S5, swapped; Pooltest 2026-10-24: auf/ab vertauscht)
};

static const uint8_t THRUSTER_COUNT =
    sizeof(THRUSTERS) / sizeof(THRUSTERS[0]);
static const int16_t CONTROL_LIMIT = 1000;
static const uint16_t MAX_OFFSET_US = 150;

// Schub-Ausgleich je PWM-Seite in Prozent: Propeller schieben in eine
// Drehrichtung staerker (Thrust asymmetry), dadurch zieht das ROV bei
// Vorwaertsfahrt schraeg zur Seite. Am Becken per GAIN,ueber,unter einstellbar
// (z. B. GAIN,100,120), im Flash gespeichert.
// Pooltest 2026-10-25 (final): 120/120.
static int16_t gainAbovePct = 120;  // Pulse ueber Neutral
static int16_t gainBelowPct = 120;  // Pulse unter Neutral

// Verstaerkung pro Thruster und PWM-Seite in Prozent, fuer einzelne Thruster,
// die in einer Richtung schwaecher schieben. Am Becken per TGAIN,n,ueber,unter
// (oder TGAIN,n,p fuer beide Seiten).
// Pooltest 2026-10-25 (final, alle Richtungen gerade): T3 unter Neutral 125 %.
static int16_t thrusterGainAbovePct[6] = {100, 100, 100, 100, 100, 100};
// Pooltest 2026-12-09: nach dem Tausch links/rechts gilt der alte Ausgleich (T3 unter Neutral 125 %)
// nicht mehr; alle 100 %. Kurs halten gleicht den Rest aus. Feinabgleich bei Bedarf per TGAIN.
static int16_t thrusterGainBelowPct[6] = {100, 100, 100, 100, 100, 100};
static const uint16_t MIN_PULSE_US = 1100;
static const uint16_t MAX_PULSE_US = 1900;
static const unsigned long COMMAND_TIMEOUT_MS = 500;

Adafruit_PWMServoDriver pca9685(0x40);

static uint16_t currentPulseUs[THRUSTER_COUNT];
static int16_t currentControl[4] = {0, 0, 0, 0};
static unsigned long lastCommandMs = 0;
static bool controlActive = false;

// ---------------------------------------------------------------------------
// Stage 5: Sensoren (Midterm "Sensor readout").
// Alle Sensoren haengen am selben I2C-Bus wie der PCA9685 (SDA 21, SCL 22).
// Beim Start wird der Bus gescannt; gefundene Sensoren werden automatisch
// benutzt, fehlende werden gemeldet und uebersprungen.
//   MS5837 (Druck/Tiefe): 0x76
//   MPU6050 / MPU6500 (IMU): 0x68 oder 0x69
// Ausgabe alle SENSOR_PERIOD_MS als eine Zeile "SENS ...".
// Befehle: ZERO = Tiefe und Gyro neu nullen, SCAN = I2C-Bus neu scannen.
// ---------------------------------------------------------------------------

static const unsigned long SENSOR_PERIOD_MS = 200;  // 5 Hz Ausgabe
static const float FLUID_DENSITY = 997.0f;          // Suesswasser (Pool)
static const float GRAVITY = 9.80665f;
static const float COMPLEMENTARY_ALPHA = 0.98f;

static MS5837 depthSensor;
static bool depthOk = false;
static float surfacePressureMbar = 0.0f;
static float depthM = 0.0f;
static float pressureMbar = 0.0f;
static float waterTempC = 0.0f;

static uint8_t imuAddress = 0;
static bool imuOk = false;
static float accMs2[3] = {0, 0, 0};
static float gyroDps[3] = {0, 0, 0};
static float gyroBias[3] = {0, 0, 0};
static float rollDeg = 0.0f;
static float pitchDeg = 0.0f;
static float yawDeg = 0.0f;  // nur Gyro-Integration, driftet
static unsigned long lastImuUs = 0;
static unsigned long lastSensorPrintMs = 0;

static bool i2cPresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

static const char *i2cGuess(uint8_t address) {
  switch (address) {
    case 0x40: return "PCA9685";
    case 0x70: return "PCA9685 all-call";
    case 0x76: return "MS5837 depth";
    case 0x68:
    case 0x69: return "MPU6050/MPU6500 IMU";
    case 0x1E: return "HMC5883L compass";
    case 0x0D: return "QMC5883L compass";
    case 0x77: return "BMP/BME280 or MS5611";
    default: return "unknown";
  }
}

static void scanI2C() {
  Serial.println("I2C scan:");
  uint8_t found = 0;
  for (uint8_t address = 1; address < 127; address++) {
    if (i2cPresent(address)) {
      Serial.printf("  0x%02X  %s\n", address, i2cGuess(address));
      found++;
    }
  }
  Serial.printf("I2C scan done, %u device(s)\n", found);
}

static bool imuWrite(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  return Wire.endTransmission() == 0;
}

static bool imuRead(uint8_t reg, uint8_t *buffer, uint8_t length) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return false;
  }
  if (Wire.requestFrom(imuAddress, length) != length) {
    return false;
  }
  for (uint8_t i = 0; i < length; i++) {
    buffer[i] = Wire.read();
  }
  return true;
}

// Rohwerte lesen: Beschleunigung in m/s^2, Drehrate in deg/s (ohne Bias).
static bool readImuRaw(float acc[3], float gyro[3]) {
  uint8_t raw[14];
  if (!imuRead(0x3B, raw, sizeof(raw))) {
    return false;
  }
  for (uint8_t i = 0; i < 3; i++) {
    int16_t a = (int16_t)((raw[2 * i] << 8) | raw[2 * i + 1]);
    int16_t g = (int16_t)((raw[8 + 2 * i] << 8) | raw[9 + 2 * i]);
    acc[i] = a / 16384.0f * GRAVITY;  // +-2 g
    gyro[i] = g / 131.0f;             // +-250 deg/s
  }
  return true;
}

// ROV muss dabei stillstehen.
static void calibrateGyro() {
  const uint16_t samples = 200;
  float sum[3] = {0, 0, 0};
  float acc[3];
  float gyro[3];
  uint16_t good = 0;
  for (uint16_t n = 0; n < samples; n++) {
    if (readImuRaw(acc, gyro)) {
      for (uint8_t i = 0; i < 3; i++) {
        sum[i] += gyro[i];
      }
      good++;
    }
    delay(3);
  }
  if (good > 0) {
    for (uint8_t i = 0; i < 3; i++) {
      gyroBias[i] = sum[i] / good;
    }
  }
  rollDeg = 0.0f;
  pitchDeg = 0.0f;
  yawDeg = 0.0f;
  lastImuUs = micros();
  Serial.printf("Gyro bias: %.2f %.2f %.2f deg/s (%u samples)\n",
                gyroBias[0], gyroBias[1], gyroBias[2], good);
}

static void initImu() {
  imuOk = false;
  if (i2cPresent(0x68)) {
    imuAddress = 0x68;
  } else if (i2cPresent(0x69)) {
    imuAddress = 0x69;
  } else {
    Serial.println("IMU: not found at 0x68/0x69");
    return;
  }

  uint8_t whoAmI = 0;
  imuRead(0x75, &whoAmI, 1);
  bool ok = imuWrite(0x6B, 0x00);   // aus dem Sleep wecken
  ok = ok && imuWrite(0x1A, 0x03);  // Tiefpass ~44 Hz
  ok = ok && imuWrite(0x1B, 0x00);  // Gyro +-250 deg/s
  ok = ok && imuWrite(0x1C, 0x00);  // Accel +-2 g
  if (!ok) {
    Serial.printf("IMU: setup failed at 0x%02X\n", imuAddress);
    return;
  }
  delay(50);
  imuOk = true;
  Serial.printf("IMU: ok at 0x%02X, WHO_AM_I=0x%02X\n", imuAddress, whoAmI);
  calibrateGyro();
}

static void initDepth() {
  depthOk = false;
  if (!i2cPresent(0x76)) {
    Serial.println("Depth: MS5837 not found at 0x76");
    return;
  }
  if (!depthSensor.init()) {
    Serial.println("Depth: MS5837 init failed (CRC)");
    return;
  }

  // Modell am plausiblen Druck erkennen: Ein 30BA, der als 02BA gerechnet
  // wird, liefert ca. 1/20 des echten Drucks (Pooltest 2026-10-26: 50 mbar
  // statt 1013 mbar). Kurs-Unterlagen: MS5837-30BA. Beim Start ist das ROV
  // an Luft oder knapp unter Wasser, also 300..1300 mbar.
  depthSensor.setFluidDensity(FLUID_DENSITY);
  const char *modelName = "30BA (30 bar)";
  depthSensor.setModel(MS5837::MS5837_30BA);
  depthSensor.read();
  float p30 = depthSensor.pressure();
  if (p30 < 300.0f || p30 > 1300.0f) {
    depthSensor.setModel(MS5837::MS5837_02BA);
    depthSensor.read();
    float p02 = depthSensor.pressure();
    if (p02 >= 300.0f && p02 <= 1300.0f) {
      modelName = "02BA (2 bar)";
    } else {
      depthSensor.setModel(MS5837::MS5837_30BA);
      Serial.printf("Depth WARNING: implausible pressure (30BA %.1f / 02BA %.1f mbar)\n",
                    p30, p02);
    }
  }
  depthOk = true;
  Serial.printf("Depth: MS5837 ok -> %s\n", modelName);
}

// Aktuellen Druck als Tiefe 0 nehmen (ROV an der Oberflaeche halten).
static void zeroDepth() {
  if (!depthOk) {
    return;
  }
  float sum = 0.0f;
  const uint8_t samples = 5;
  for (uint8_t n = 0; n < samples; n++) {
    depthSensor.read();
    sum += depthSensor.pressure();
  }
  surfacePressureMbar = sum / samples;
  Serial.printf("Depth zero: %.1f mbar\n", surfacePressureMbar);
  if (surfacePressureMbar < 900.0f || surfacePressureMbar > 1100.0f) {
    Serial.println("Depth WARNING: surface pressure not ~1013 mbar -> "
                   "wrong sensor model or ROV not at surface");
  }
}

static void initSensors() {
  scanI2C();
  initDepth();
  zeroDepth();
  initImu();
}

static void updateImu() {
  float acc[3];
  float gyro[3];
  if (!readImuRaw(acc, gyro)) {
    return;
  }
  unsigned long nowUs = micros();
  float dt = (nowUs - lastImuUs) / 1000000.0f;
  lastImuUs = nowUs;
  if (dt <= 0.0f || dt > 0.5f) {
    dt = 0.0f;
  }

  for (uint8_t i = 0; i < 3; i++) {
    accMs2[i] = acc[i];
    gyroDps[i] = gyro[i] - gyroBias[i];
  }

  // Lage aus der Schwerkraft, mit dem Gyro geglaettet (Komplementaerfilter).
  float accRoll = atan2f(accMs2[1], accMs2[2]) * RAD_TO_DEG;
  float accPitch =
      atan2f(-accMs2[0], sqrtf(accMs2[1] * accMs2[1] + accMs2[2] * accMs2[2])) *
      RAD_TO_DEG;
  rollDeg = COMPLEMENTARY_ALPHA * (rollDeg + gyroDps[0] * dt) +
            (1.0f - COMPLEMENTARY_ALPHA) * accRoll;
  pitchDeg = COMPLEMENTARY_ALPHA * (pitchDeg + gyroDps[1] * dt) +
             (1.0f - COMPLEMENTARY_ALPHA) * accPitch;
  yawDeg += gyroDps[2] * dt;
}

static void updateSensors() {
  if (imuOk) {
    updateImu();
  }

  unsigned long nowMs = millis();
  if (nowMs - lastSensorPrintMs < SENSOR_PERIOD_MS) {
    return;
  }
  lastSensorPrintMs = nowMs;

  if (depthOk) {
    depthSensor.read();  // blockiert ca. 40 ms
    pressureMbar = depthSensor.pressure();
    waterTempC = depthSensor.temperature();
    depthM = (pressureMbar - surfacePressureMbar) * 100.0f /
             (FLUID_DENSITY * GRAVITY);
  }

  Serial.print("SENS");
  if (depthOk) {
    Serial.printf(" depth=%.3fm p=%.1fmbar T=%.1fC", depthM, pressureMbar,
                  waterTempC);
  } else {
    Serial.print(" depth=n/a");
  }
  if (imuOk) {
    Serial.printf(" | roll=%.1f pitch=%.1f yaw=%.1f deg"
                  " | acc=%.2f,%.2f,%.2f m/s2 | gyro=%.1f,%.1f,%.1f dps",
                  rollDeg, pitchDeg, yawDeg, accMs2[0], accMs2[1], accMs2[2],
                  gyroDps[0], gyroDps[1], gyroDps[2]);
  } else {
    Serial.print(" | imu=n/a");
  }
  Serial.println();
}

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
    offsetUs = offsetUs * (offsetUs >= 0 ? gainAbovePct : gainBelowPct) / 100;
    offsetUs = offsetUs *
               (offsetUs >= 0 ? thrusterGainAbovePct[i] : thrusterGainBelowPct[i]) /
               100;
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

// ---------------------------------------------------------------------------
// Laufrichtung pro Thruster am Becken umdrehen, ohne neu zu flashen.
//   DIRS        aktuelle Richtungen anzeigen
//   DIR,n,v     Thruster n (1..6) auf v (+1 oder -1) setzen und speichern
//   DIRRESET    gespeicherte Richtungen loeschen (nach Neustart gelten die
//               Werte aus dem Code)
// Gespeicherte Werte ueberschreiben beim Start die Werte aus dem Code.
// ---------------------------------------------------------------------------
static Preferences prefs;

static void printDirections() {
  Serial.print("DIRS");
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    Serial.printf(" T%u=%+d", i + 1, THRUSTERS[i].direction);
  }
  Serial.println();
}

static void printGains() {
  Serial.printf("GAIN above=%d%% below=%d%%\n", gainAbovePct, gainBelowPct);
}

static void setGains(int above, int below) {
  if (above < 50 || above > 200 || below < 50 || below > 200) {
    Serial.println("ERR GAIN: use GAIN,<above>,<below> in percent, 50..200");
    return;
  }
  stopAll();
  controlActive = false;
  gainAbovePct = above;
  gainBelowPct = below;
  prefs.begin("rov", false);
  prefs.putShort("ga", gainAbovePct);
  prefs.putShort("gb", gainBelowPct);
  prefs.end();
  Serial.print("OK ");
  printGains();
}

static void printThrusterGains() {
  Serial.print("TGAIN");
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    Serial.printf(" T%u=%d/%d%%", i + 1, thrusterGainAbovePct[i],
                  thrusterGainBelowPct[i]);
  }
  Serial.println();
}

static void setThrusterGain(int index, int above, int below) {
  if (index < 1 || index > THRUSTER_COUNT || above < 50 || above > 200 ||
      below < 50 || below > 200) {
    Serial.println("ERR TGAIN: use TGAIN,1..6,<above>,<below> (percent 50..200)");
    return;
  }
  stopAll();
  controlActive = false;
  thrusterGainAbovePct[index - 1] = above;
  thrusterGainBelowPct[index - 1] = below;
  char key[4];
  prefs.begin("rov", false);
  snprintf(key, sizeof(key), "a%u", index - 1);
  prefs.putShort(key, (int16_t)above);
  snprintf(key, sizeof(key), "b%u", index - 1);
  prefs.putShort(key, (int16_t)below);
  prefs.end();
  Serial.print("OK ");
  printThrusterGains();
}

static void loadDirections() {
  prefs.begin("rov", true);
  bool any = false;
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    char key[4];
    snprintf(key, sizeof(key), "d%u", i);
    if (prefs.isKey(key)) {
      int8_t value = prefs.getChar(key, THRUSTERS[i].direction);
      if (value == 1 || value == -1) {
        THRUSTERS[i].direction = value;
        any = true;
      }
    }
  }
  gainAbovePct = prefs.getShort("ga", gainAbovePct);
  gainBelowPct = prefs.getShort("gb", gainBelowPct);
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    char key[4];
    snprintf(key, sizeof(key), "a%u", i);
    thrusterGainAbovePct[i] = prefs.getShort(key, thrusterGainAbovePct[i]);
    snprintf(key, sizeof(key), "b%u", i);
    thrusterGainBelowPct[i] = prefs.getShort(key, thrusterGainBelowPct[i]);
  }
  prefs.end();
  Serial.print(any ? "Directions (saved values active): " : "Directions (from code): ");
  printDirections();
  printGains();
  printThrusterGains();
}

static void setDirection(int index, int value) {
  if (index < 1 || index > THRUSTER_COUNT || (value != 1 && value != -1)) {
    Serial.println("ERR DIR: use DIR,1..6,+1 or DIR,1..6,-1");
    return;
  }
  stopAll();
  controlActive = false;
  THRUSTERS[index - 1].direction = (int8_t)value;
  char key[4];
  snprintf(key, sizeof(key), "d%u", index - 1);
  prefs.begin("rov", false);
  prefs.putChar(key, (int8_t)value);
  prefs.end();
  Serial.printf("OK DIR T%d=%+d (saved)\n", index, value);
  printDirections();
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

  if (command.equalsIgnoreCase("ZERO")) {
    zeroDepth();
    if (imuOk) {
      calibrateGyro();
    }
    Serial.println("OK ZERO");
    return;
  }

  if (command.equalsIgnoreCase("TGAIN")) {
    printThrusterGains();
    return;
  }

  int tgIndex;
  int tgAbove;
  int tgBelow;
  int tgCount = sscanf(command.c_str(), "TGAIN,%d,%d,%d", &tgIndex, &tgAbove, &tgBelow);
  if (tgCount == 3) {
    setThrusterGain(tgIndex, tgAbove, tgBelow);
    return;
  }
  if (tgCount == 2) {
    setThrusterGain(tgIndex, tgAbove, tgAbove);
    return;
  }

  if (command.equalsIgnoreCase("GAIN")) {
    printGains();
    return;
  }

  int gainAbove;
  int gainBelow;
  if (sscanf(command.c_str(), "GAIN,%d,%d", &gainAbove, &gainBelow) == 2) {
    setGains(gainAbove, gainBelow);
    return;
  }

  if (command.equalsIgnoreCase("DIRS")) {
    printDirections();
    return;
  }

  if (command.equalsIgnoreCase("DIRRESET")) {
    prefs.begin("rov", false);
    prefs.clear();
    prefs.end();
    Serial.println("OK DIRRESET (restart to use code values)");
    return;
  }

  int dirIndex;
  int dirValue;
  if (sscanf(command.c_str(), "DIR,%d,%d", &dirIndex, &dirValue) == 2) {
    setDirection(dirIndex, dirValue);
    return;
  }

  // Servo (Greifer) an den freien Ausgaengen S7 oder S8 des Boards. S1-S8 liegen
  // auf den PCA9685-Kanaelen 8-15 (Kurs-Code 0_PCA9685OutputCheck.cpp), S1-S6
  // sind die Thruster und bleiben gesperrt; die Kanaele 0-7 gehoeren zu den
  // Motor-Ausgaengen M1-M4 des Boards. SERVO,<7|8>,<us> mit 500..2500 us,
  // SERVO,<7|8>,0 schaltet das Signal ab (Servo wird kraftlos).
  // STOP und die Funkstille-Sicherung lassen den Servo, wo er ist.
  if (command.startsWith("SERVO,")) {
    int servoOutput;
    int servoUs;
    if (sscanf(command.c_str(), "SERVO,%d,%d", &servoOutput, &servoUs) == 2 &&
        (servoOutput == 7 || servoOutput == 8) &&
        (servoUs == 0 || (servoUs >= 500 && servoUs <= 2500))) {
      uint8_t servoChannel = (uint8_t)(servoOutput + 7);  // S7 -> 14, S8 -> 15
      if (servoUs == 0) {
        pca9685.setPWM(servoChannel, 0, 4096);
      } else {
        pca9685.setPWM(servoChannel, 0, usToTicks((uint16_t)servoUs));
      }
      Serial.printf("OK SERVO S%d us=%d\n", servoOutput, servoUs);
    } else {
      Serial.println("ERR SERVO: SERVO,<7|8>,<500-2500 oder 0>");
    }
    return;
  }

  if (command.equalsIgnoreCase("SCAN")) {
    scanI2C();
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
  unsigned long armStartMs = millis();

  // Sensoren initialisieren, waehrend die ESCs scharf schalten.
  // ROV dabei ruhig und an der Oberflaeche halten (Gyro- und Tiefen-Null).
  loadDirections();
  initSensors();
  while (millis() - armStartMs < 2000) {
    delay(10);
  }

  Serial.println("READY");
  Serial.println("Protocol: C,surge,sway,yaw,heave");
  Serial.println("Range: -1000..1000; timeout: 500ms; STOP; STATUS");
  Serial.println("Sensors: SENS line every 200ms; ZERO; SCAN");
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

  updateSensors();
}
