#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <Preferences.h>
#include "rov_control.h"

// Stage 6 = Stage 5 (Remote Control + Sensoren) + Regelung fuer das Final Demo:
//   - Tiefe halten und Kurs halten (PID, im ESP32 mit 50 Hz)
//   - Lage per Komplementaerfilter mit fester Abtastrate (SLAM-Lab)
//   - Drucksensor ohne Blockieren (20 Hz statt 5 Hz)
//   - optional der Rohdatenstrom des Kurses (I2CSTART), fuer ROS/Kursskripte
// Thruster-Kalibrierung, Richtungen, GAIN und TGAIN sind unveraendert aus Stage 5.
// Der Regelungskern liegt in include/rov_control.h und ist am PC getestet
// (test_host/sim_holds.cpp).
//
// Protokoll (115200 Baud, eine Zeile pro Befehl):
//   C,surge,sway,yaw,heave   je -1000..1000; surge +vor, sway +rechts,
//                            yaw +im Uhrzeigersinn, heave +auf
//   STOP                     alles neutral, Halte-Regler aus
//   HOLD                     Zustand anzeigen
//   HOLD,D,1[,m]             Tiefe halten (aktuelle Tiefe oder Zielwert in m)
//   HOLD,D,0                 Tiefe halten aus
//   HOLD,Y,1[,grad]          Kurs halten (aktueller Kurs oder Zielwert)
//   HOLD,Y,0 / HOLD,0        Kurs halten aus / beide aus
//   PID / PID,D,kp,ki,kd / PID,Y,kp,ki,kd     Reglerwerte (gespeichert)
//   EXPO,D|Y,wert   DBC,D|Y,wert              Schubkennlinie / Totzonen-Ausgleich
//   YAWCAL                   Vorzeichen der Gierachse bestimmen (im Wasser!)
//   YSIGN,1|-1               Vorzeichen von Hand setzen
//   RATE,hz                  SENS-Zeilen pro Sekunde (1..50)
//   ZERO SCAN STATUS VERSION DIRS DIR GAIN TGAIN DIRRESET   wie Stage 5
//   I2CSTART I2CSTOP I2CSCAN Rohdatenstrom im Kursformat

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
static const char *FW_VERSION = "stage6 2026-11-16";

Adafruit_PWMServoDriver pca9685(0x40);
static Preferences prefs;

static uint16_t currentPulseUs[THRUSTER_COUNT];
static int16_t pilot[4] = {0, 0, 0, 0};           // letzter C-Befehl
static int16_t currentControl[4] = {0, 0, 0, 0};  // tatsaechlich gemischt (nach Reglern)
static unsigned long lastCommandMs = 0;
static bool controlActive = false;
static bool holdsNeedResume = false;

// ---------------------------------------------------------------------------
// Sensoren am I2C-Bus (SDA 21, SCL 22): PCA9685 0x40, MS5837 0x76, MPU6050 0x68/0x69
// ---------------------------------------------------------------------------
static const float FLUID_DENSITY = 997.0f;  // Suesswasser (Pool)
static const float GRAVITY = 9.80665f;
static const unsigned long IMU_PERIOD_US = 5000;      // 200 Hz
static const unsigned long CONTROL_PERIOD_US = 20000; // 50 Hz
static const unsigned long BARO_PERIOD_MS = 50;       // 20 Hz
static const unsigned long BARO_CONV_US = 10000;      // OSR 4096: max. 9,04 ms
static const uint8_t BARO_ADDR = 0x76;
static const uint8_t BARO_CMD_D1 = 0x48;              // Druck, OSR 4096
static const uint8_t BARO_CMD_D2 = 0x58;              // Temperatur, OSR 4096

static uint16_t baroProm[8] = {0};
static int baroModel = 0;  // 0 = 30BA, 1 = 02BA
static bool depthOk = false;
static float surfacePressureMbar = 1013.25f;
static float pressureMbar = 0.0f;
static float waterTempC = 0.0f;
static float depthM = 0.0f;
static uint8_t baroRaw[6] = {0};
static bool baroRawValid = false;
enum BaroState { BARO_IDLE, BARO_WAIT_D1, BARO_WAIT_D2 };
static BaroState baroState = BARO_IDLE;
static unsigned long baroT0Us = 0;
static unsigned long baroNextMs = 0;
static unsigned long baroLastSampleUs = 0;
static uint32_t baroD1 = 0;
static uint8_t baroFails = 0;

static uint8_t imuAddress = 0;
static bool imuOk = false;
static uint8_t imuWho = 0;
static uint8_t imuRaw[14] = {0};
static float accMs2[3] = {0, 0, 0};
static float gyroDps[3] = {0, 0, 0};
static float gyroBias[3] = {0, 0, 0};
static unsigned long lastImuUs = 0;
static unsigned long lastControlUs = 0;
static unsigned long lastSensorPrintMs = 0;
static uint8_t telemetryHz = 10;

static rov::Attitude attitude;
static rov::DepthFilter depthFilter;
static rov::HoldAxis holdDepth;
static rov::HoldAxis holdYaw;
static bool yawSignCalibrated = false;
static float holdDepthBadS = 0.0f;
static float holdYawBadS = 0.0f;

static bool i2cStreamEnabled = false;
static unsigned long lastI2cStreamUs = 0;

static void stopAll();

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

// ---- IMU -------------------------------------------------------------------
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
  if (!imuRead(0x3B, imuRaw, sizeof(imuRaw))) {
    return false;
  }
  for (uint8_t i = 0; i < 3; i++) {
    int16_t a = (int16_t)((imuRaw[2 * i] << 8) | imuRaw[2 * i + 1]);
    int16_t g = (int16_t)((imuRaw[8 + 2 * i] << 8) | imuRaw[9 + 2 * i]);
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
  attitude.reset();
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
  imuRead(0x75, &imuWho, 1);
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
  Serial.printf("IMU: ok at 0x%02X, WHO_AM_I=0x%02X\n", imuAddress, imuWho);
  calibrateGyro();
}

static void imuTick(float dt) {
  float acc[3];
  float gyro[3];
  if (!readImuRaw(acc, gyro)) {
    return;
  }
  for (uint8_t i = 0; i < 3; i++) {
    accMs2[i] = acc[i];
    gyroDps[i] = gyro[i] - gyroBias[i];
  }
  attitude.update(accMs2, gyroDps, dt);
}

// ---- Drucksensor MS5837 (eigener Treiber, blockiert die Schleife nicht) ----
static bool baroCmd(uint8_t command) {
  Wire.beginTransmission(BARO_ADDR);
  Wire.write(command);
  return Wire.endTransmission() == 0;
}

static bool baroReadAdc(uint32_t &value, uint8_t *raw3) {
  if (!baroCmd(0x00)) {
    return false;
  }
  if (Wire.requestFrom(BARO_ADDR, (uint8_t)3) != 3) {
    return false;
  }
  raw3[0] = Wire.read();
  raw3[1] = Wire.read();
  raw3[2] = Wire.read();
  value = ((uint32_t)raw3[0] << 16) | ((uint32_t)raw3[1] << 8) | raw3[2];
  return value != 0;
}

// Eine komplette Messung mit Warten (nur fuer Start und ZERO).
static bool baroSampleBlocking(uint32_t &d1, uint32_t &d2) {
  uint8_t raw[3];
  if (!baroCmd(BARO_CMD_D1)) return false;
  delay(11);
  if (!baroReadAdc(d1, raw)) return false;
  if (!baroCmd(BARO_CMD_D2)) return false;
  delay(11);
  return baroReadAdc(d2, raw);
}

static void initDepth() {
  depthOk = false;
  baroState = BARO_IDLE;
  if (!i2cPresent(BARO_ADDR)) {
    Serial.println("Depth: MS5837 not found at 0x76");
    return;
  }
  baroCmd(0x1E);  // Reset
  delay(10);
  for (uint8_t i = 0; i < 7; i++) {
    if (!baroCmd((uint8_t)(0xA0 + i * 2)) || Wire.requestFrom(BARO_ADDR, (uint8_t)2) != 2) {
      Serial.println("Depth: MS5837 PROM read failed");
      return;
    }
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    baroProm[i] = ((uint16_t)hi << 8) | lo;
  }
  baroProm[7] = 0;
  if ((baroProm[0] >> 12) != rov::ms5837Crc4(baroProm)) {
    Serial.println("Depth: MS5837 init failed (CRC)");
    return;
  }
  // Modell am plausiblen Druck erkennen (Kurs: 30BA). Ein 30BA, der als 02BA
  // gerechnet wird, liefert ca. 1/20 des echten Drucks (Pooltest 2026-10-26).
  uint32_t d1 = 0, d2 = 0;
  if (!baroSampleBlocking(d1, d2)) {
    Serial.println("Depth: MS5837 no conversion result");
    return;
  }
  float p30, p02, t30, t02;
  rov::ms5837Compensate(baroProm, d1, d2, 0, p30, t30);
  rov::ms5837Compensate(baroProm, d1, d2, 1, p02, t02);
  baroModel = 0;
  if ((p30 < 300.0f || p30 > 1300.0f) && p02 >= 300.0f && p02 <= 1300.0f) {
    baroModel = 1;
  } else if (p30 < 300.0f || p30 > 1300.0f) {
    Serial.printf("Depth WARNING: implausible pressure (30BA %.1f / 02BA %.1f mbar)\n", p30, p02);
  }
  depthOk = true;
  baroFails = 0;
  Serial.printf("Depth: MS5837 ok -> %s\n", baroModel == 1 ? "02BA (2 bar)" : "30BA (30 bar)");
}

// Aktuellen Druck als Tiefe 0 nehmen (ROV an der Oberflaeche halten).
static void zeroDepth() {
  if (!depthOk) {
    return;
  }
  float sum = 0.0f;
  uint8_t good = 0;
  for (uint8_t n = 0; n < 5; n++) {
    uint32_t d1 = 0, d2 = 0;
    float p, t;
    if (baroSampleBlocking(d1, d2)) {
      rov::ms5837Compensate(baroProm, d1, d2, baroModel, p, t);
      sum += p;
      good++;
    }
  }
  if (good == 0) {
    Serial.println("Depth zero failed: no samples");
    return;
  }
  surfacePressureMbar = sum / good;
  baroState = BARO_IDLE;
  depthFilter.reset();
  Serial.printf("Depth zero: %.1f mbar\n", surfacePressureMbar);
  if (surfacePressureMbar < 900.0f || surfacePressureMbar > 1100.0f) {
    Serial.println("Depth WARNING: surface pressure not ~1013 mbar -> "
                   "wrong sensor model or ROV not at surface");
  }
}

static void baroFail() {
  baroState = BARO_IDLE;
  if (baroFails < 255) baroFails++;
  if (baroFails == 20) {
    Serial.println("Depth WARNING: MS5837 not answering");
  }
}

static void baroTick() {
  if (!depthOk) {
    return;
  }
  unsigned long nowUs = micros();
  switch (baroState) {
    case BARO_IDLE:
      if ((long)(millis() - baroNextMs) >= 0) {
        baroNextMs = millis() + BARO_PERIOD_MS;
        if (baroCmd(BARO_CMD_D1)) {
          baroT0Us = nowUs;
          baroState = BARO_WAIT_D1;
        } else {
          baroFail();
        }
      }
      break;
    case BARO_WAIT_D1:
      if ((unsigned long)(nowUs - baroT0Us) >= BARO_CONV_US) {
        if (baroReadAdc(baroD1, baroRaw) && baroCmd(BARO_CMD_D2)) {
          baroT0Us = micros();
          baroState = BARO_WAIT_D2;
        } else {
          baroFail();
        }
      }
      break;
    case BARO_WAIT_D2:
      if ((unsigned long)(nowUs - baroT0Us) >= BARO_CONV_US) {
        uint32_t d2 = 0;
        if (baroReadAdc(d2, baroRaw + 3)) {
          rov::ms5837Compensate(baroProm, baroD1, d2, baroModel, pressureMbar, waterTempC);
          depthM = (pressureMbar - surfacePressureMbar) * 100.0f / (FLUID_DENSITY * GRAVITY);
          float dt = (float)((unsigned long)(nowUs - baroLastSampleUs)) / 1000000.0f;
          baroLastSampleUs = nowUs;
          depthFilter.update(depthM, dt);
          baroRawValid = true;
          baroFails = 0;
          baroState = BARO_IDLE;
        } else {
          baroFail();
        }
      }
      break;
  }
}

static void initSensors() {
  scanI2C();
  initDepth();
  zeroDepth();
  initImu();
}

// ---- Thruster --------------------------------------------------------------
// PCA9685 arbeitet in Ticks; alle uebrigen Werte sind Mikrosekunden.
static uint16_t usToTicks(uint16_t pulseUs) {
  return (uint16_t)(((uint32_t)pulseUs * 4096UL + 10000UL) / 20000UL);
}

static void setThruster(uint8_t index, uint16_t pulseUs, bool force = false) {
  pulseUs = constrain(pulseUs, MIN_PULSE_US, MAX_PULSE_US);
  if (!force && pulseUs == currentPulseUs[index]) {
    return;  // unveraendert: kein I2C-Verkehr noetig
  }
  currentPulseUs[index] = pulseUs;
  pca9685.setPWM(THRUSTERS[index].channel, 0, usToTicks(pulseUs));
}

static void stopAll() {
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    setThruster(i, THRUSTERS[i].neutralUs, true);
  }
  for (uint8_t i = 0; i < 4; i++) {
    currentControl[i] = 0;
    pilot[i] = 0;
  }
}

static int16_t clampControl(int value) {
  return (int16_t)constrain(value, -CONTROL_LIMIT, CONTROL_LIMIT);
}

// Mischer unveraendert aus Stage 4/5 (inkl. GAIN/TGAIN aus den Pooltests).
static void applyControl(int surge, int sway, int yaw, int heave) {
  surge = clampControl(surge);
  sway = clampControl(sway);
  yaw = clampControl(yaw);
  heave = clampControl(heave);

  int32_t logical[6] = {
      surge + sway + yaw,
      surge - sway - yaw,
      surge - sway + yaw,
      surge + sway - yaw,
      heave,
      heave,
  };

  // Bei mehreren Achsen gemeinsam skalieren, damit die Proportionen bleiben.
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

// ---- Halte-Regler ----------------------------------------------------------
static void configureHolds() {
  // Startwerte aus der Simulation (test_host/sim_holds.cpp); am Becken per PID,... anpassen.
  holdDepth.g = {2600.0f, 400.0f, 3000.0f};
  holdDepth.slew = 0.12f;           // m/s
  holdDepth.slewAccel = 0.05f;      // m/s^2
  holdDepth.lagLimit = 0.10f;       // m
  holdDepth.integDeadzone = 0.012f; // m
  holdDepth.settleRate = 0.03f;     // m/s
  holdYaw.g = {26.0f, 5.0f, 18.0f};
  holdYaw.angular = true;
  holdYaw.slew = 30.0f;             // Grad/s
  holdYaw.slewAccel = 20.0f;        // Grad/s^2
  holdYaw.lagLimit = 12.0f;         // Grad
  holdYaw.integDeadzone = 1.5f;     // Grad
  holdYaw.settleRate = 8.0f;        // Grad/s
}

static void printHold() {
  Serial.print("HOLD D:");
  if (holdDepth.on) Serial.printf("%.2f", holdDepth.target); else Serial.print("off");
  Serial.print(" Y:");
  if (holdYaw.on) Serial.printf("%.1f", holdYaw.target); else Serial.print("off");
  Serial.println();
}

static void printPid() {
  Serial.printf("PID D=%.0f,%.0f,%.0f Y=%.1f,%.1f,%.1f | EXPO D=%.2f Y=%.2f | DBC D=%.0f Y=%.0f | YSIGN=%+d%s\n",
                holdDepth.g.kp, holdDepth.g.ki, holdDepth.g.kd,
                holdYaw.g.kp, holdYaw.g.ki, holdYaw.g.kd,
                holdDepth.expo, holdYaw.expo, holdDepth.dbComp, holdYaw.dbComp,
                attitude.yawSign > 0 ? 1 : -1, yawSignCalibrated ? "" : " (YAWCAL offen)");
}

static void savePidSettings() {
  prefs.begin("rov", false);
  prefs.putFloat("kpd", holdDepth.g.kp);
  prefs.putFloat("kid", holdDepth.g.ki);
  prefs.putFloat("kdd", holdDepth.g.kd);
  prefs.putFloat("kpy", holdYaw.g.kp);
  prefs.putFloat("kiy", holdYaw.g.ki);
  prefs.putFloat("kdy", holdYaw.g.kd);
  prefs.putFloat("exd", holdDepth.expo);
  prefs.putFloat("exy", holdYaw.expo);
  prefs.putFloat("dbd", holdDepth.dbComp);
  prefs.putFloat("dby", holdYaw.dbComp);
  prefs.end();
}

static void controlTick(float dt) {
  if (!controlActive || dt <= 0.0f) {
    return;
  }
  if (holdsNeedResume) {
    // Nach Unterbrechung nicht springen: Sollwert startet an der aktuellen Lage.
    if (holdDepth.on) holdDepth.enableAt(holdDepth.target, depthFilter.z);
    if (holdYaw.on) holdYaw.enableAt(holdYaw.target, attitude.yawDeg);
    holdsNeedResume = false;
  }
  float heave = pilot[3];
  float yaw = pilot[2];
  if (holdDepth.on) {
    if (depthOk && depthFilter.started && baroFails < 20) {
      heave = holdDepth.update(pilot[3], depthFilter.z, depthFilter.vz, dt, +1.0f);
      // Schutz: bleibt der Fehler lange gross, stimmt etwas nicht (Sensor, Richtung).
      holdDepthBadS = (!holdDepth.overriding && fabsf(depthFilter.z - holdDepth.setpoint) > 0.6f)
                          ? holdDepthBadS + dt : 0.0f;
      if (holdDepthBadS > 8.0f) {
        holdDepth.disable();
        heave = 0;
        Serial.println("HOLD D off: error stays large (check sensor / heave direction)");
      }
    } else {
      holdDepth.disable();
      Serial.println("HOLD D off: no depth sensor");
    }
  }
  if (holdYaw.on) {
    if (imuOk) {
      yaw = holdYaw.update(pilot[2], attitude.yawDeg, attitude.yawRateDps, dt, -1.0f);
      holdYawBadS = (!holdYaw.overriding &&
                     fabsf(rov::wrapDeg(attitude.yawDeg - holdYaw.setpoint)) > 45.0f)
                        ? holdYawBadS + dt : 0.0f;
      if (holdYawBadS > 3.0f) {
        holdYaw.disable();
        yaw = 0;
        Serial.println("HOLD Y off: error stays large (run YAWCAL in the water)");
      }
    } else {
      holdYaw.disable();
      Serial.println("HOLD Y off: no IMU");
    }
  }
  applyControl(pilot[0], pilot[1], (int)lroundf(yaw), (int)lroundf(heave));
}

// Vorzeichen der Gierachse bestimmen: kurz im Uhrzeigersinn drehen und die
// gemessene Drehrate ansehen. Nur im Wasser, ROV frei.
static void yawCal() {
  if (!imuOk) {
    Serial.println("ERR YAWCAL: no IMU");
    return;
  }
  holdDepth.disable();
  holdYaw.disable();
  controlActive = false;
  stopAll();
  attitude.yawSign = 1.0f;
  float sum = 0.0f;
  int n = 0;
  unsigned long t0 = millis();
  unsigned long lastUs = micros();
  applyControl(0, 0, 300, 0);
  while (millis() - t0 < 1300) {
    unsigned long nowUs = micros();
    imuTick((float)((unsigned long)(nowUs - lastUs)) / 1000000.0f);
    lastUs = nowUs;
    if (millis() - t0 > 400) {
      sum += attitude.yawRateDps;
      n++;
    }
    delay(5);
  }
  stopAll();
  lastImuUs = micros();
  float mean = n > 0 ? sum / n : 0.0f;
  if (fabsf(mean) < 3.0f) {
    Serial.printf("ERR YAWCAL: no rotation measured (%.1f dps). ROV in the water and free?\n", mean);
    return;
  }
  attitude.yawSign = mean > 0 ? 1.0f : -1.0f;
  yawSignCalibrated = true;
  prefs.begin("rov", false);
  prefs.putChar("ys", attitude.yawSign > 0 ? 1 : -1);
  prefs.end();
  Serial.printf("OK YAWCAL: yaw sign %+d (measured %.1f dps), saved\n",
                attitude.yawSign > 0 ? 1 : -1, mean);
}

// ---- Ausgaben --------------------------------------------------------------
static void printStatus() {
  Serial.printf("CTRL surge=%d sway=%d yaw=%d heave=%d | PWM",
                currentControl[0], currentControl[1],
                currentControl[2], currentControl[3]);
  for (uint8_t i = 0; i < THRUSTER_COUNT; i++) {
    Serial.printf(" T%u=%uus", i + 1, currentPulseUs[i]);
  }
  Serial.println();
}

static void printSens() {
  Serial.print("SENS");
  if (depthOk) {
    Serial.printf(" depth=%.3fm p=%.1fmbar T=%.1fC", depthFilter.started ? depthFilter.z : depthM,
                  pressureMbar, waterTempC);
  } else {
    Serial.print(" depth=n/a");
  }
  if (imuOk) {
    Serial.printf(" | roll=%.1f pitch=%.1f yaw=%.1f deg"
                  " | acc=%.2f,%.2f,%.2f m/s2 | gyro=%.1f,%.1f,%.1f dps",
                  attitude.rollDeg, attitude.pitchDeg, attitude.yawDeg,
                  accMs2[0], accMs2[1], accMs2[2], gyroDps[0], gyroDps[1], gyroDps[2]);
  } else {
    Serial.print(" | imu=n/a");
  }
  Serial.print(" | hold=D:");
  if (holdDepth.on) Serial.printf("%.2f", holdDepth.target); else Serial.print("off");
  Serial.print(",Y:");
  if (holdYaw.on) Serial.printf("%.1f", holdYaw.target); else Serial.print("off");
  Serial.printf(" | u=%d,%d", currentControl[3], currentControl[2]);
  Serial.println();
}

// Rohdatenstrom im Format der Kurs-Firmware (remote_control+sensors.cpp):
//   I2C,100,<ms>,68=<14 Byte hex>,76=<6 Byte hex>
static void printHex(const uint8_t *buffer, uint8_t length) {
  for (uint8_t i = 0; i < length; i++) {
    Serial.printf("%02X", buffer[i]);
  }
}

static void printI2cInit() {
  if (imuOk) Serial.printf("I2C,init,68,WHO=%02X\n", imuWho);
  else Serial.println("I2C,init,68,missing");
  if (depthOk) {
    Serial.print("I2C,init,76,MS5837,PROM=");
    for (uint8_t i = 0; i < 8; i++) {
      Serial.printf("%04X", baroProm[i]);
    }
    Serial.println();
  } else {
    Serial.println("I2C,init,76,missing");
  }
}

static void printI2cSample() {
  Serial.printf("I2C,100,%lu,68=", millis());
  if (imuOk) printHex(imuRaw, sizeof(imuRaw)); else Serial.print("--");
  Serial.print(",76=");
  if (depthOk && baroRawValid) printHex(baroRaw, sizeof(baroRaw)); else Serial.print("--");
  Serial.println();
}

// ---------------------------------------------------------------------------
// Einstellungen im Flash (ueberschreiben beim Start die Werte aus dem Code):
// DIR, GAIN, TGAIN wie Stage 5; neu PID, EXPO, DBC, YSIGN, RATE.
// DIRRESET loescht alle gespeicherten Einstellungen.
// ---------------------------------------------------------------------------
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

static void pauseForSettingChange() {
  stopAll();
  controlActive = false;
  holdsNeedResume = true;
}

static void setGains(int above, int below) {
  if (above < 50 || above > 200 || below < 50 || below > 200) {
    Serial.println("ERR GAIN: use GAIN,<above>,<below> in percent, 50..200");
    return;
  }
  pauseForSettingChange();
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
  pauseForSettingChange();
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

static void loadSettings() {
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
  holdDepth.g.kp = prefs.getFloat("kpd", holdDepth.g.kp);
  holdDepth.g.ki = prefs.getFloat("kid", holdDepth.g.ki);
  holdDepth.g.kd = prefs.getFloat("kdd", holdDepth.g.kd);
  holdYaw.g.kp = prefs.getFloat("kpy", holdYaw.g.kp);
  holdYaw.g.ki = prefs.getFloat("kiy", holdYaw.g.ki);
  holdYaw.g.kd = prefs.getFloat("kdy", holdYaw.g.kd);
  holdDepth.expo = prefs.getFloat("exd", holdDepth.expo);
  holdYaw.expo = prefs.getFloat("exy", holdYaw.expo);
  holdDepth.dbComp = prefs.getFloat("dbd", holdDepth.dbComp);
  holdYaw.dbComp = prefs.getFloat("dby", holdYaw.dbComp);
  if (prefs.isKey("ys")) {
    attitude.yawSign = prefs.getChar("ys", 1) >= 0 ? 1.0f : -1.0f;
    yawSignCalibrated = true;
  }
  telemetryHz = prefs.getUChar("rate", telemetryHz);
  prefs.end();
  Serial.print(any ? "Directions (saved values active): " : "Directions (from code): ");
  printDirections();
  printGains();
  printThrusterGains();
  printPid();
}

static void setDirection(int index, int value) {
  if (index < 1 || index > THRUSTER_COUNT || (value != 1 && value != -1)) {
    Serial.println("ERR DIR: use DIR,1..6,+1 or DIR,1..6,-1");
    return;
  }
  pauseForSettingChange();
  THRUSTERS[index - 1].direction = (int8_t)value;
  char key[4];
  snprintf(key, sizeof(key), "d%u", index - 1);
  prefs.begin("rov", false);
  prefs.putChar(key, (int8_t)value);
  prefs.end();
  Serial.printf("OK DIR T%d=%+d (saved)\n", index, value);
  printDirections();
}

static void handleHold(const char *text) {
  char axis = 0;
  int on = 0;
  float value = 0.0f;
  int n = sscanf(text, "HOLD,%c,%d,%f", &axis, &on, &value);
  if (n < 2) {
    int both = 1;
    if (sscanf(text, "HOLD,%d", &both) == 1 && both == 0) {
      holdDepth.disable();
      holdYaw.disable();
    }
    printHold();
    return;
  }
  if (axis == 'D' || axis == 'd') {
    if (!on) {
      holdDepth.disable();
    } else if (!depthOk || !depthFilter.started) {
      Serial.println("ERR HOLD D: no depth sensor");
    } else if (n == 3) {
      holdDepth.enableAt(constrain(value, 0.05f, 3.0f), depthFilter.z);
    } else {
      holdDepth.enable(depthFilter.z);
    }
    holdDepthBadS = 0.0f;
  } else if (axis == 'Y' || axis == 'y') {
    if (!on) {
      holdYaw.disable();
    } else if (!imuOk) {
      Serial.println("ERR HOLD Y: no IMU");
    } else if (n == 3) {
      holdYaw.enableAt(rov::wrapDeg(value), attitude.yawDeg);
    } else {
      holdYaw.enable(attitude.yawDeg);
    }
    holdYawBadS = 0.0f;
    if (on && !yawSignCalibrated) {
      Serial.println("WARN HOLD Y: yaw sign not calibrated, run YAWCAL in the water first");
    }
  } else {
    Serial.println("ERR HOLD: use HOLD,D,1[,m] HOLD,D,0 HOLD,Y,1[,deg] HOLD,Y,0 HOLD,0");
    return;
  }
  printHold();
}

static void handleCommand(String command) {
  command.trim();
  if (command.length() == 0) {
    return;
  }
  const char *text = command.c_str();

  // Fahrbefehl zuerst (kommt 20-mal pro Sekunde).
  int surge;
  int sway;
  int yaw;
  int heave;
  if (text[0] == 'C' && text[1] == ',' &&
      sscanf(text, "C,%d,%d,%d,%d", &surge, &sway, &yaw, &heave) == 4) {
    pilot[0] = clampControl(surge);
    pilot[1] = clampControl(sway);
    pilot[2] = clampControl(yaw);
    pilot[3] = clampControl(heave);
    lastCommandMs = millis();
    if (!controlActive) {
      controlActive = true;
      holdsNeedResume = true;
    }
    return;
  }

  if (command.equalsIgnoreCase("STOP") || command == "0") {
    holdDepth.disable();
    holdYaw.disable();
    stopAll();
    controlActive = false;
    Serial.println("OK STOP");
    return;
  }

  if (command.equalsIgnoreCase("VERSION")) {
    Serial.printf("VERSION %s\n", FW_VERSION);
    return;
  }

  if (command.equalsIgnoreCase("HOLD") || command.startsWith("HOLD,")) {
    handleHold(text);
    return;
  }

  if (command.equalsIgnoreCase("PID")) {
    printPid();
    return;
  }
  char axis = 0;
  float kp, ki, kd;
  if (sscanf(text, "PID,%c,%f,%f,%f", &axis, &kp, &ki, &kd) == 4) {
    rov::HoldAxis *hold = (axis == 'D' || axis == 'd') ? &holdDepth
                          : (axis == 'Y' || axis == 'y') ? &holdYaw : nullptr;
    if (hold == nullptr || kp < 0 || ki < 0 || kd < 0 || kp > 20000 || ki > 20000 || kd > 20000) {
      Serial.println("ERR PID: use PID,D,kp,ki,kd or PID,Y,kp,ki,kd");
      return;
    }
    hold->g = {kp, ki, kd};
    hold->integ = 0;
    savePidSettings();
    Serial.print("OK ");
    printPid();
    return;
  }
  float value;
  if (sscanf(text, "EXPO,%c,%f", &axis, &value) == 2 && value >= 1.0f && value <= 2.5f) {
    ((axis == 'D' || axis == 'd') ? holdDepth : holdYaw).expo = value;
    savePidSettings();
    Serial.print("OK ");
    printPid();
    return;
  }
  if (sscanf(text, "DBC,%c,%f", &axis, &value) == 2 && value >= 0.0f && value <= 200.0f) {
    ((axis == 'D' || axis == 'd') ? holdDepth : holdYaw).dbComp = value;
    savePidSettings();
    Serial.print("OK ");
    printPid();
    return;
  }

  if (command.equalsIgnoreCase("YAWCAL")) {
    yawCal();
    return;
  }
  int sign;
  if (sscanf(text, "YSIGN,%d", &sign) == 1 && (sign == 1 || sign == -1)) {
    attitude.yawSign = (float)sign;
    yawSignCalibrated = true;
    prefs.begin("rov", false);
    prefs.putChar("ys", (int8_t)sign);
    prefs.end();
    Serial.print("OK ");
    printPid();
    return;
  }

  int rate;
  if (sscanf(text, "RATE,%d", &rate) == 1 && rate >= 1 && rate <= 50) {
    telemetryHz = (uint8_t)rate;
    prefs.begin("rov", false);
    prefs.putUChar("rate", telemetryHz);
    prefs.end();
    Serial.printf("OK RATE %u Hz\n", telemetryHz);
    return;
  }

  if (command.equalsIgnoreCase("ZERO")) {
    pauseForSettingChange();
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
  int tgCount = sscanf(text, "TGAIN,%d,%d,%d", &tgIndex, &tgAbove, &tgBelow);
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
  if (sscanf(text, "GAIN,%d,%d", &gainAbove, &gainBelow) == 2) {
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
    Serial.println("OK DIRRESET (all saved settings cleared, restart to use code values)");
    return;
  }
  int dirIndex;
  int dirValue;
  if (sscanf(text, "DIR,%d,%d", &dirIndex, &dirValue) == 2) {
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

  // Rohdatenstrom wie in der Kurs-Firmware
  if (command.equalsIgnoreCase("I2CSCAN")) {
    Serial.print("I2CSCAN,ok");
    for (uint8_t addr = 0x03; addr <= 0x77; addr++) {
      if (i2cPresent(addr)) {
        Serial.printf(",%02X", addr);
      }
    }
    Serial.println();
    return;
  }
  if (command.equalsIgnoreCase("I2CSTART")) {
    printI2cInit();
    i2cStreamEnabled = true;
    lastI2cStreamUs = micros();
    Serial.println("I2C,start");
    return;
  }
  if (command.equalsIgnoreCase("I2CSTOP")) {
    i2cStreamEnabled = false;
    Serial.println("I2C,stop");
    return;
  }

  Serial.printf("ERR command: %s\n", text);
}

// Zeilen ohne Warten einlesen (readStringUntil kann die Regelung 20 ms aufhalten).
static char lineBuffer[96];
static uint8_t lineLength = 0;

static void readSerial() {
  uint8_t budget = 96;
  while (budget-- > 0 && Serial.available() > 0) {
    char ch = (char)Serial.read();
    if (ch == '\n' || ch == '\r') {
      if (lineLength > 0) {
        lineBuffer[lineLength] = 0;
        lineLength = 0;
        handleCommand(String(lineBuffer));
      }
    } else if (lineLength < sizeof(lineBuffer) - 1) {
      lineBuffer[lineLength++] = ch;
    } else {
      lineLength = 0;  // ueberlange Zeile verwerfen
    }
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000);
  Wire.setTimeOut(20);

  pca9685.begin();
  pca9685.setPWMFreq(50);
  delay(10);

  // Jeden ESC auf seinem eigenen Neutralwert halten, bis alle scharf sind.
  stopAll();
  unsigned long armStartMs = millis();

  // Sensoren initialisieren, waehrend die ESCs scharf schalten.
  // ROV dabei ruhig und an der Oberflaeche halten (Gyro- und Tiefen-Null).
  configureHolds();
  loadSettings();
  initSensors();
  while (millis() - armStartMs < 2000) {
    delay(10);
  }
  lastImuUs = lastControlUs = lastI2cStreamUs = micros();
  baroLastSampleUs = micros();

  Serial.println("READY");
  Serial.printf("VERSION %s\n", FW_VERSION);
  Serial.println("Protocol: C,surge,sway,yaw,heave");
  Serial.println("Range: -1000..1000; timeout: 500ms; STOP; STATUS");
  Serial.println("Sensors: SENS lines (RATE,hz); ZERO; SCAN; HOLD; PID; YAWCAL");
}

void loop() {
  readSerial();

  if (controlActive &&
      (unsigned long)(millis() - lastCommandMs) > COMMAND_TIMEOUT_MS) {
    stopAll();
    controlActive = false;
    holdsNeedResume = true;  // Regler bleiben gewaehlt, ruhen aber bis zum naechsten Befehl
    Serial.println("TIMEOUT STOP");
  }

  unsigned long nowUs = micros();
  if (imuOk && (unsigned long)(nowUs - lastImuUs) >= IMU_PERIOD_US) {
    float dt = (float)((unsigned long)(nowUs - lastImuUs)) / 1000000.0f;
    lastImuUs = nowUs;
    imuTick(dt);
  }

  baroTick();

  nowUs = micros();
  if ((unsigned long)(nowUs - lastControlUs) >= CONTROL_PERIOD_US) {
    float dt = (float)((unsigned long)(nowUs - lastControlUs)) / 1000000.0f;
    lastControlUs = nowUs;
    controlTick(dt > 0.1f ? 0.1f : dt);
  }

  if (i2cStreamEnabled) {
    nowUs = micros();
    if ((unsigned long)(nowUs - lastI2cStreamUs) >= 10000) {
      lastI2cStreamUs += 10000;
      if ((unsigned long)(nowUs - lastI2cStreamUs) > 50000) {
        lastI2cStreamUs = nowUs;
      }
      printI2cSample();
    }
  } else {
    unsigned long nowMs = millis();
    if (nowMs - lastSensorPrintMs >= 1000UL / telemetryHz) {
      lastSensorPrintMs = nowMs;
      printSens();
    }
  }
}
