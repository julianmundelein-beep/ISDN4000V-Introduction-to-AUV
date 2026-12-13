// Firmware-Test am PC: Die echte Firmware-Datei (Stage 5 oder 6) laeuft gegen
// simulierte Sensoren, Thruster-Ausgaenge und ein einfaches ROV-Modell.
// Aufruf ueber run_tests.sh. STAGE=5 gibt nur die Vergleichswerte aus,
// STAGE=6 prueft zusaetzlich Regler, Sicherungen und den Kurs-Rohdatenstrom.
#include "Arduino.h"
#include "Wire.h"
#include FIRMWARE

static int failures = 0;
static void check(bool ok, const char *what) {
  printf("%s  %s\n", ok ? "PASS" : "FAIL", what);
  if (!ok) failures++;
}
static void send(const std::string &s) {
  for (char c : s) Serial.in.push_back(c);
  Serial.in.push_back('\n');
}
static void runFor(double sec) {
  uint64_t end = stub::nowUs + (uint64_t)(sec * 1e6);
  while (stub::nowUs < end) {
    loop();
    stub::advance(200);
  }
}
// Fahrbefehl 20-mal pro Sekunde wiederholen, wie die Steuerprogramme.
static void drive(const std::string &cmd, double sec) {
  for (double t = 0; t < sec; t += 0.05) {
    send(cmd);
    runFor(0.05);
  }
}
static std::vector<std::string> takeLines() {
  std::vector<std::string> v;
  size_t pos = 0, nl;
  while ((nl = Serial.out.find('\n', pos)) != std::string::npos) {
    v.push_back(Serial.out.substr(pos, nl - pos));
    pos = nl + 1;
  }
  Serial.out.erase(0, pos);
  return v;
}
static std::string findLine(const std::vector<std::string> &v, const char *needle, bool last = true) {
  std::string r;
  for (auto &l : v)
    if (l.find(needle) != std::string::npos) {
      r = l;
      if (!last) break;
    }
  return r;
}
static double field(const std::string &line, const char *key) {
  size_t p = line.find(key);
  return p == std::string::npos ? NAN : atof(line.c_str() + p + strlen(key));
}

// ---- ROV-Modell ------------------------------------------------------------
struct World {
  bool on = false;
  double depth = 0, vz = 0, yawDeg = 0, rDps = 0, fHeave = 0, tYaw = 0;
  double imuSign = -1;      // IMU-z zeigt nach oben: Rechtsdrehung = negative Drehrate
  double netDown = -0.2;    // N; negativ = leichter Auftrieb
  double yawDisturb = 0;    // Nm
} world;

static double thrustN(double logicalUs) {
  double a = fabs(logicalUs), db = 8.0;
  if (a <= db) return 0;
  double f = 2.5 * pow((a - db) / (180.0 - db), 1.5);
  return logicalUs > 0 ? f : -0.8 * f;
}
static void physicsStep(double dt) {
  if (!world.on) return;
  double L[6];
  for (int i = 0; i < 6; i++) {
    double pulse = stub::pwmTicks[THRUSTERS[i].channel] * 20000.0 / 4096.0;
    L[i] = (pulse - THRUSTERS[i].neutralUs) * THRUSTERS[i].direction;
  }
  double heave = thrustN(L[4]) + thrustN(L[5]);                                   // + = auf
  double yaw = (thrustN(L[0]) - thrustN(L[1]) + thrustN(L[2]) - thrustN(L[3])) * 0.105;  // Nm, + = rechtsherum
  world.fHeave += (heave - world.fHeave) * dt / 0.15;
  world.tYaw += (yaw - world.tYaw) * dt / 0.15;
  double acc = (-world.fHeave + world.netDown - 2.0 * world.vz - 40.0 * fabs(world.vz) * world.vz) / 9.0;
  world.vz += acc * dt;
  world.depth += world.vz * dt;
  if (world.depth < 0) { world.depth = 0; if (world.vz < 0) world.vz = 0; }
  double r = world.rDps / 57.29578;
  double rdot = (world.tYaw + world.yawDisturb - 0.05 * r - 0.3 * fabs(r) * r) / 0.3;
  world.rDps += rdot * dt * 57.29578;
  world.yawDeg += world.rDps * dt;
  stub::pressureMbar = 1013.25 + world.depth * 997.0 * 9.80665 / 100.0;
  stub::gyroDps[2] = world.imuSign * world.rDps;
}

int main() {
  stub::physics = physicsStep;
  setup();
  auto boot = takeLines();
  check(!findLine(boot, "READY").empty(), "Start: READY");
  check(!findLine(boot, "MS5837 ok").empty() && findLine(boot, "02BA").empty(), "Start: MS5837 als 30BA erkannt");
  check(!findLine(boot, "IMU: ok").empty(), "Start: IMU erkannt");
  std::string bias = findLine(boot, "Gyro bias:");
  check(bias.find("0.40 -0.30 0.20") != std::string::npos, "Start: Gyro-Nullpunkt gemessen");

  // Vergleichswerte fuer Stage 5 <-> Stage 6
  runFor(1.0);
  std::string sens = findLine(takeLines(), "SENS depth=");
  printf("CMP P_SURFACE %.1f\n", field(sens, " p="));
  stub::pressureMbar = 1013.25 + 0.5 * 997.0 * 9.80665 / 100.0;
  runFor(1.5);
  sens = findLine(takeLines(), "SENS depth=");
  printf("CMP P_HALF_METER %.1f DEPTH %.2f\n", field(sens, " p="), field(sens, "depth="));
  check(fabs(field(sens, "depth=") - 0.5) < 0.01, "Tiefe: 0,50 m wird angezeigt");
  stub::pressureMbar = 1013.25;

  {  // Greifer-Servo: nur S7/S8 (PCA-Kanaele 14/15), Thruster-Kanaele bleiben unberuehrt
    uint16_t before[6];
    for (int i = 0; i < 6; i++) before[i] = stub::pwmTicks[8 + i];
    send("SERVO,7,1500");
    send("SERVO,6,1500");
    send("SERVO,0,1500");
    send("SERVO,8,3000");
    runFor(0.1);
    auto v = takeLines();
    bool same = true;
    for (int i = 0; i < 6; i++) same = same && before[i] == stub::pwmTicks[8 + i];
    check(!findLine(v, "OK SERVO S7 us=1500").empty() && stub::pwmTicks[14] == 307, "SERVO,7,1500: S7 = Kanal 14 auf 307 Ticks");
    check(!findLine(v, "ERR SERVO").empty() && same && stub::pwmTicks[0] == 0 && stub::pwmTicks[15] == 0,
          "SERVO: Thruster-Ausgang, Motor-Kanal und 3000 us abgelehnt, Thruster unveraendert");
    send("SERVO,7,0");
    send("SERVO,8,2000");
    runFor(0.1);
    takeLines();
    check(stub::pwmTicks[14] == 4096 && stub::pwmTicks[15] == 410, "SERVO,7,0: Signal aus; SERVO,8,2000: Kanal 15");
  }

  for (const char *q : {"DIRS", "GAIN", "TGAIN"}) {
    send(q);
    runFor(0.1);
    auto v = takeLines();
    printf("CMP %s\n", findLine(v, q).c_str());
  }
  int cmds[][4] = {{1000, 0, 0, 0}, {-1000, 0, 0, 0}, {0, 1000, 0, 0}, {0, -1000, 0, 0}, {0, 0, 1000, 0},
                   {0, 0, -1000, 0}, {0, 0, 0, 1000}, {0, 0, 0, -1000}, {500, 500, 0, 0}, {300, -200, 150, -400},
                   {1000, 1000, 1000, 1000}, {-700, 300, -1000, 250}, {37, -12, 5, -3}, {0, 0, 0, 0}};
  for (auto &c : cmds) {
    char buf[64];
    snprintf(buf, sizeof(buf), "C,%d,%d,%d,%d", c[0], c[1], c[2], c[3]);
    send(buf);
    runFor(0.06);
    printf("CMP MIX %s ->", buf);
    for (int i = 0; i < 6; i++) printf(" %u", stub::pwmTicks[THRUSTERS[i].channel]);
    printf("\n");
  }
  send("C,500,0,0,0");
  runFor(0.8);
  auto wd = takeLines();
  bool neutral = true;
  for (int i = 0; i < 6; i++)
    neutral = neutral && stub::pwmTicks[THRUSTERS[i].channel] ==
                             (uint16_t)(((uint32_t)THRUSTERS[i].neutralUs * 4096UL + 10000UL) / 20000UL);
  check(!findLine(wd, "TIMEOUT STOP").empty() && neutral, "Sicherung: ohne Befehle nach 0,5 s alle Thruster neutral");

#if STAGE >= 6
  // --- Gier-Vorzeichen ---
  world.on = true;
  world.imuSign = -1;
  send("YAWCAL");
  runFor(2.0);
  auto yc = takeLines();
  check(!findLine(yc, "OK YAWCAL: yaw sign -1").empty(), "YAWCAL: IMU-z nach oben -> Vorzeichen -1");
  world.imuSign = +1; world.rDps = 0;
  runFor(3.0);
  send("YAWCAL");
  runFor(2.0);
  yc = takeLines();
  check(!findLine(yc, "OK YAWCAL: yaw sign +1").empty(), "YAWCAL: IMU-z nach unten -> Vorzeichen +1");
  world.imuSign = -1; world.rDps = 0;
  runFor(3.0);
  send("YAWCAL");
  runFor(4.0);
  takeLines();

  // --- Tiefe halten ---
  world.depth = 0.40; world.vz = 0;
  drive("C,0,0,0,0", 1.0);
  send("HOLD,D,1,0.80");
  drive("C,0,0,0,0", 25.0);
  check(fabs(world.depth - 0.80) < 0.05, "Tiefe halten: 0,40 -> 0,80 m erreicht (+-5 cm)");
  printf("     Tiefe nach 25 s: %.3f m\n", world.depth);
  double worst = 0;
  for (int i = 0; i < 100; i++) { drive("C,0,0,0,0", 0.1); worst = std::max(worst, fabs(world.depth - 0.80)); }
  check(worst < 0.05, "Tiefe halten: bleibt 10 s innerhalb +-5 cm");
  printf("     groesste Abweichung: %.1f cm\n", worst * 100);
  drive("C,0,0,0,-600", 2.5);                      // Pilot taucht ab
  double atRelease = world.depth;
  drive("C,0,0,0,0", 12.0);
  check(world.depth > 0.95 && fabs(world.depth - atRelease) < 0.15, "Tiefe halten: Pilot-Vorrang, neue Tiefe wird gehalten");
  printf("     losgelassen bei %.2f m, gehalten bei %.2f m\n", atRelease, world.depth);
  drive("C,600,300,0,0", 3.0);                     // fahren, Tiefe muss bleiben
  check(fabs(world.vz) < 0.05, "Tiefe halten: bleibt aktiv beim Vorwaerts-/Seitwaertsfahren");

  // --- Kurs halten ---
  send("HOLD,Y,1");
  world.yawDisturb = 0.05;                         // Kabel zieht
  double yaw0 = world.yawDeg;
  drive("C,0,0,0,0", 10.0);
  check(fabs(world.yawDeg - yaw0) < 5.0, "Kurs halten: haelt gegen Stoermoment (+-5 Grad)");
  printf("     Abweichung nach 10 s: %.1f Grad\n", world.yawDeg - yaw0);
  auto ls = takeLines();
  double est = field(findLine(ls, "SENS depth="), "yaw=");
  send("HOLD,Y,1," + std::to_string(rov::wrapDeg((float)est + 90.0f)));
  double before = world.yawDeg;
  drive("C,0,0,0,0", 12.0);
  check(fabs((world.yawDeg - before) - 90.0) < 6.0, "Kurs halten: Drehung um 90 Grad nach rechts");
  printf("     gedreht um %.1f Grad\n", world.yawDeg - before);
  world.yawDisturb = 0;

  // --- STOP und Sicherungen ---
  send("STOP");
  runFor(0.2);
  send("HOLD");
  runFor(0.1);
  check(!findLine(takeLines(), "HOLD D:off Y:off").empty(), "STOP schaltet beide Halte-Regler aus");

  send("YSIGN,1");                                 // absichtlich falsches Vorzeichen
  drive("C,0,0,0,0", 0.5);
  send("HOLD,Y,1");
  world.rDps = 25;                                 // angestossen
  drive("C,0,0,0,0", 12.0);
  ls = takeLines();
  check(!findLine(ls, "HOLD Y off: error stays large").empty(), "Sicherung: falsches Gier-Vorzeichen -> Kurs halten schaltet ab");
  send("YSIGN,-1");
  send("STOP");
  runFor(2.0);
  world.rDps = 0; world.tYaw = 0;

  world.depth = 0.6; world.vz = 0;
  drive("C,0,0,0,0", 1.0);
  send("HOLD,D,1");
  drive("C,0,0,0,0", 1.0);
  stub::baroPresent = false;                       // Sensor faellt aus
  drive("C,0,0,0,0", 3.0);
  ls = takeLines();
  check(!findLine(ls, "HOLD D off: no depth sensor").empty(), "Sicherung: Drucksensor faellt aus -> Tiefe halten schaltet ab");
  stub::baroPresent = true;
  send("STOP");
  runFor(1.0);

  // --- Einstellungen bleiben nach Neustart ---
  send("PID,D,1111,222,3333");
  send("RATE,25");
  runFor(0.2);
  takeLines();
  setup();
  auto reboot = takeLines();
  check(findLine(reboot, "PID D=1111,222,3333").find("YSIGN=-1") != std::string::npos,
        "Neustart: PID-Werte und Gier-Vorzeichen bleiben gespeichert");
  check(!findLine(reboot, "T3=100/100%").empty() && !findLine(reboot, "GAIN above=120% below=120%").empty(),
        "Neustart: GAIN/TGAIN aus den Pooltests unveraendert");
  runFor(1.0);
  int n = 0;
  for (auto &l : takeLines()) n += l.rfind("SENS", 0) == 0;
  check(n >= 22 && n <= 27, "RATE,25: etwa 25 SENS-Zeilen pro Sekunde");

  // --- Rohdatenstrom im Kursformat ---
  world.on = false;
  stub::pressureMbar = 1100.0; stub::gyroDps[2] = 10.0; stub::accelG[0] = 0.1;
  send("I2CSTART");
  runFor(1.0);
  send("I2CSTOP");
  runFor(0.1);
  auto raw = takeLines();
  int samples = 0;
  FILE *f = fopen(RAWFILE, "w");
  for (auto &l : raw) {
    if (l.rfind("I2C,", 0) == 0) { fprintf(f, "%s\n", l.c_str()); samples += l.rfind("I2C,100,", 0) == 0; }
  }
  fclose(f);
  check(samples >= 95 && samples <= 105, "Rohdatenstrom: etwa 100 Zeilen pro Sekunde");
  printf("     %d Rohdaten-Zeilen, I2C-Schreibzugriffe gesamt: %ld\n", samples, stub::i2cWrites);
#endif
  printf("%s (%d Fehler)\n", failures ? "TEST FEHLGESCHLAGEN" : "ALLE TESTS BESTANDEN", failures);
  return failures ? 1 : 0;
}
