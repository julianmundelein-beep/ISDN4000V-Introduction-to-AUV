// Simulationstest der Halte-Regler (Tiefe, Kurs) aus include/rov_control.h
// gegen ein einfaches ROV-Modell. Laeuft am PC:
//   clang++ -std=c++17 -O2 -I../include sim_holds.cpp -o /tmp/sim_holds && /tmp/sim_holds
// Mit Argument "search" werden Reglerwerte gesucht, sonst die Standardwerte geprueft.
//
// Das Modell ist grob (Masse, Widerstand, Schub sind geschaetzt). Deshalb wird
// jeder Reglersatz gegen viele Varianten geprueft (Schub x0,5 bis x2, Masse,
// Totzone der ESCs, Auftriebsfehler). Die Werte sind Startwerte fuer das Becken.
#include <cstdio>
#include <cstring>
#include <random>
#include <vector>
#include <algorithm>
#include "rov_control.h"

struct Plant {
  double fmax = 5.0;      // N (bzw. Nm) bei Befehl 1000
  double mass = 9.0;      // kg inkl. mitbewegtem Wasser (bzw. kg m^2)
  double c1 = 2.0, c2 = 40.0;  // Widerstand linear / quadratisch
  double deadband = 60;   // Befehlseinheiten ohne Schub (ESC-Totzone)
  double asym = 0.8;      // Schub in Gegenrichtung
  double tau = 0.15;      // Traegheit des Antriebs (s)
  double bias = 0.3;      // Dauerstoerung (N bzw. Nm), z. B. Auftriebsfehler/Kabelzug
  double power = 1.4;     // Schub ~ Befehl^power
  double x = 0, v = 0, f = 0;

  double thrust(double u) const {
    double a = fabs(u);
    if (a <= deadband) return 0;
    double t = fmax * pow((a - deadband) / (1000.0 - deadband), power);
    return u > 0 ? t : -asym * t;
  }
  // actSign: +1, wenn positiver Befehl x vergroessert (Kurs), -1 wenn er x verkleinert (Tiefe)
  void step(double u, double dt, double actSign) {
    f += (thrust(u) - f) * dt / tau;
    double acc = (actSign * f + bias - c1 * v - c2 * fabs(v) * v) / mass;
    v += acc * dt;
    x += v * dt;
  }
};

struct Result { double overshoot, settle, steady, effort, worstErr; bool stable; };

// Tiefe: Start in 0,30 m, Ziel 0,80 m nach 2 s, Stoerung laeuft durch.
static Result runDepth(rov::PidGains g, Plant p, unsigned seed, bool pilotTest = false) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.004);
  rov::HoldAxis hold; hold.g = g; hold.settleRate = 0.03f; hold.slew = 0.12f; hold.slewAccel = 0.05f; hold.lagLimit = 0.10f; hold.integDeadzone = 0.012f;
  rov::DepthFilter filt;
  p.x = 0.30; p.v = 0;
  const double dt = 0.001;
  double tCtrl = 0, tBaro = 0, u = 0, pilot = 0;
  std::vector<double> delay(30, p.x);  // 30 ms Messverzoegerung
  Result r{0, -1, 0, 0, 0, true};
  double target = 0.30; hold.enable(0.30f);
  double effortSum = 0; int effortN = 0; double lastU = 0;
  double settledSince = -1;
  for (double t = 0; t < 30.0; t += dt) {
    delay.push_back(p.x); double zDelayed = delay.front(); delay.erase(delay.begin());
    if (t >= tBaro) {
      tBaro += 0.05;
      double z = zDelayed + noise(rng);
      z = round(z / 0.0028) * 0.0028;
      filt.update((float)z, 0.05f);
    }
    if (!pilotTest && t >= 2.0 && target < 0.5) { target = 0.80; hold.enableAt(0.80f, filt.z); }
    if (pilotTest) pilot = (t >= 2.0 && t < 5.0) ? -500 : 0;  // Pilot taucht 3 s ab
    if (t >= tCtrl) {
      tCtrl += 0.02;
      u = hold.update((float)pilot, filt.z, filt.vz, 0.02f, +1.0f);
      effortSum += fabs(u - lastU); effortN++; lastU = u;
    }
    p.step(u, dt, -1.0);
    if (fabs(p.x) > 5 || p.x < -0.5) { r.stable = false; break; }
    if (!pilotTest && t > 2.0) {
      r.overshoot = std::max(r.overshoot, p.x - 0.80);
      if (fabs(p.x - 0.80) < 0.04) { if (settledSince < 0) settledSince = t; }
      else settledSince = -1;
      if (t > 20.0) r.worstErr = std::max(r.worstErr, fabs(p.x - 0.80));
    }
    if (pilotTest && t > 12.0) r.worstErr = std::max(r.worstErr, fabs(p.x - hold.target));
  }
  r.settle = settledSince < 0 ? 99 : settledSince - 2.0;
  r.steady = fabs(p.x - (pilotTest ? hold.target : 0.80));
  r.effort = effortN ? effortSum / effortN : 0;
  return r;
}

// Kurs: Ziel 45 Grad nach 1 s; Dauerstoerung (Kabelzug).
static Result runYaw(rov::PidGains g, Plant p, unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<double> noise(0.0, 0.15);
  rov::HoldAxis hold; hold.g = g; hold.angular = true; hold.settleRate = 8.0f; hold.slew = 30.0f; hold.slewAccel = 20.0f; hold.lagLimit = 12.0f; hold.integDeadzone = 1.5f;
  const double RAD = 57.29578;
  p.x = 0; p.v = 0;
  const double dt = 0.001;
  double tCtrl = 0, u = 0, lastU = 0, effortSum = 0; int effortN = 0;
  hold.enable(0);
  Result r{0, -1, 0, 0, 0, true};
  double settledSince = -1;
  for (double t = 0; t < 20.0; t += dt) {
    if (t >= 1.0 && hold.target < 1) hold.enableAt(45.0f, rov::wrapDeg((float)(p.x * RAD)));
    if (t >= tCtrl) {
      tCtrl += 0.02;
      float yaw = rov::wrapDeg((float)(p.x * RAD));
      float rate = (float)(p.v * RAD + noise(rng));
      u = hold.update(0, yaw, rate, 0.02f, -1.0f);
      effortSum += fabs(u - lastU); effortN++; lastU = u;
    }
    p.step(u, dt, +1.0);
    double deg = p.x * RAD;
    if (fabs(deg) > 400) { r.stable = false; break; }
    if (t > 1.0) {
      r.overshoot = std::max(r.overshoot, deg - 45.0);
      if (fabs(deg - 45.0) < 3.0) { if (settledSince < 0) settledSince = t; }
      else settledSince = -1;
      if (t > 14.0) r.worstErr = std::max(r.worstErr, fabs(deg - 45.0));
    }
  }
  r.settle = settledSince < 0 ? 99 : settledSince - 1.0;
  r.steady = fabs(p.x * RAD - 45.0);
  r.effort = effortN ? effortSum / effortN : 0;
  return r;
}

static std::vector<Plant> depthPlants() {
  std::vector<Plant> v;
  for (double fmax : {2.5, 5.0, 10.0})
    for (double mass : {7.0, 11.0})
      for (double db : {10.0, 90.0})
        for (double bias : {-0.4, 0.5})
          for (double power : {1.0, 1.5, 2.0}) {
            Plant p; p.fmax = fmax; p.mass = mass; p.deadband = db; p.bias = bias; p.power = power; v.push_back(p);
          }
  return v;
}
static std::vector<Plant> yawPlants() {
  std::vector<Plant> v;
  for (double fmax : {0.6, 1.2, 2.4})
    for (double inertia : {0.2, 0.45})
      for (double db : {10.0, 90.0})
        for (double bias : {0.0, 0.08})
          for (double power : {1.0, 1.5, 2.0}) {
            Plant p; p.fmax = fmax; p.mass = inertia; p.c1 = 0.05; p.c2 = 0.3; p.deadband = db; p.bias = bias; p.power = power;
            v.push_back(p);
          }
  return v;
}

struct Summary { double cost, maxOver, maxSettle, maxSteady, meanEffort; int unstable; };

template <typename F>
static Summary evaluate(rov::PidGains g, const std::vector<Plant> &plants, F run, double overScale, double steadyScale) {
  Summary s{0, 0, 0, 0, 0, 0};
  for (size_t i = 0; i < plants.size(); i++) {
    Result r = run(g, plants[i], 100 + (unsigned)i);
    if (!r.stable) { s.unstable++; s.cost += 1000; continue; }
    s.maxOver = std::max(s.maxOver, r.overshoot);
    s.maxSettle = std::max(s.maxSettle, r.settle);
    s.maxSteady = std::max(s.maxSteady, r.worstErr);
    s.meanEffort += r.effort / plants.size();
    s.cost += r.settle + 30 * r.overshoot / overScale + 30 * r.worstErr / steadyScale + r.effort / 20.0;
  }
  s.cost /= plants.size();
  return s;
}

int main(int argc, char **argv) {
  bool search = argc > 1 && strcmp(argv[1], "search") == 0;
  auto dPlants = depthPlants();
  auto yPlants = yawPlants();
  auto depthRun = [](rov::PidGains g, Plant p, unsigned s) { return runDepth(g, p, s); };
  auto yawRun = [](rov::PidGains g, Plant p, unsigned s) { return runYaw(g, p, s); };

  rov::PidGains gd{2600, 400, 3000};  // Standardwerte Tiefe (Krafteinheiten pro m, pro m*s, pro m/s)
  rov::PidGains gy{26, 5, 18};         // Standardwerte Kurs (Krafteinheiten pro Grad, Grad*s, Grad/s)

  if (search) {
    double best = 1e9; rov::PidGains bg{};
    for (float kp : {800.f, 1200.f, 1800.f, 2600.f, 3600.f})
      for (float ki : {200.f, 400.f, 800.f})
        for (float kd : {1200.f, 2000.f, 3000.f, 4000.f, 5500.f}) {
          Summary s = evaluate({kp, ki, kd}, dPlants, depthRun, 0.10, 0.03);
          double cost = s.cost + kp / 800.0;  // niedrigere Verstaerkung bevorzugen (Robustheit)
          if (s.maxOver < 0.12 && s.maxSettle < 20) printf("  D kp=%4.0f ki=%4.0f kd=%4.0f | ueber %.1f cm | settle %.1f s | rest %.1f cm | unruhe %.0f | kosten %.1f\n", kp, ki, kd, s.maxOver*100, s.maxSettle, s.maxSteady*100, s.meanEffort, cost);
          if (cost < best) { best = cost; bg = {kp, ki, kd}; }
        }
    printf("Tiefe  beste Werte: kp=%.0f ki=%.0f kd=%.0f (Kosten %.2f)\n", bg.kp, bg.ki, bg.kd, best);
    best = 1e9; rov::PidGains by{};
    for (float kp : {5.f, 8.f, 12.f, 18.f, 26.f})
      for (float ki : {2.f, 5.f, 10.f})
        for (float kd : {3.f, 5.f, 8.f, 12.f, 18.f}) {
          Summary s = evaluate({kp, ki, kd}, yPlants, yawRun, 10.0, 3.0);
          double cost = s.cost + kp / 6.0;
          if (s.maxOver < 12 && s.maxSettle < 20) printf("  Y kp=%4.1f ki=%4.1f kd=%4.1f | ueber %.1f Grad | settle %.1f s | rest %.1f Grad | unruhe %.0f | kosten %.1f\n", kp, ki, kd, s.maxOver, s.maxSettle, s.maxSteady, s.meanEffort, cost);
          if (cost < best) { best = cost; by = {kp, ki, kd}; }
        }
    printf("Kurs   beste Werte: kp=%.1f ki=%.1f kd=%.1f (Kosten %.2f)\n", by.kp, by.ki, by.kd, best);
    gd = bg; gy = by;
  }

  if (argc > 7 && strcmp(argv[1], "detail") == 0) {
    gd = {(float)atof(argv[2]), (float)atof(argv[3]), (float)atof(argv[4])};
    gy = {(float)atof(argv[5]), (float)atof(argv[6]), (float)atof(argv[7])};
    for (size_t i = 0; i < dPlants.size(); i++) {
      Result r = runDepth(gd, dPlants[i], 100 + (unsigned)i);
      printf("  Tiefe Schub %4.1f N Masse %4.1f Totzone %2.0f Stoerung %+.1f Kennlinie ^%.1f | ueber %5.1f cm | settle %5.1f s | rest %4.1f cm\n",
             dPlants[i].fmax, dPlants[i].mass, dPlants[i].deadband, dPlants[i].bias, dPlants[i].power, r.overshoot * 100, r.settle, r.worstErr * 100);
    }
    for (size_t i = 0; i < yPlants.size(); i++) {
      Result r = runYaw(gy, yPlants[i], 100 + (unsigned)i);
      printf("  Kurs Moment %3.1f Nm Traegheit %4.2f Totzone %2.0f Stoerung %.2f Kennlinie ^%.1f | ueber %5.1f Grad | settle %5.1f s | rest %4.1f Grad\n",
             yPlants[i].fmax, yPlants[i].mass, yPlants[i].deadband, yPlants[i].bias, yPlants[i].power, r.overshoot, r.settle, r.worstErr);
    }
  }
  Summary sd = evaluate(gd, dPlants, depthRun, 0.10, 0.03);
  printf("\nTIEFE kp=%.0f ki=%.0f kd=%.0f ueber %zu Modellvarianten (0,30 -> 0,80 m mit Profil 0,12 m/s):\n", gd.kp, gd.ki, gd.kd, dPlants.size());
  printf("  instabil: %d | max. Ueberschwingen %.1f cm | laengste Einschwingzeit (+-4 cm) %.1f s | groesster Restfehler %.1f cm | Stellunruhe %.0f\n",
         sd.unstable, sd.maxOver * 100, sd.maxSettle, sd.maxSteady * 100, sd.meanEffort);
  double worstPilot = 0; int unstablePilot = 0;
  for (size_t i = 0; i < dPlants.size(); i++) {
    Result r = runDepth(gd, dPlants[i], 500 + (unsigned)i, true);
    if (!r.stable) unstablePilot++;
    worstPilot = std::max(worstPilot, r.worstErr);
  }
  printf("  Pilot taucht 3 s ab und laesst los: instabil %d | groesste Abweichung vom neuen Ziel danach %.1f cm\n",
         unstablePilot, worstPilot * 100);

  Summary sy = evaluate(gy, yPlants, yawRun, 10.0, 3.0);
  printf("\nKURS  kp=%.1f ki=%.1f kd=%.1f ueber %zu Modellvarianten (0 -> 45 Grad mit Profil 30 Grad/s):\n", gy.kp, gy.ki, gy.kd, yPlants.size());
  printf("  instabil: %d | max. Ueberschwingen %.1f Grad | laengste Einschwingzeit (+-3 Grad) %.1f s | groesster Restfehler %.1f Grad | Stellunruhe %.0f\n",
         sy.unstable, sy.maxOver, sy.maxSettle, sy.maxSteady, sy.meanEffort);
  bool ok = sd.unstable == 0 && sy.unstable == 0 && unstablePilot == 0;
  printf("\n%s\n", ok ? "ERGEBNIS: alle Varianten stabil" : "ERGEBNIS: FEHLER - instabile Varianten");
  return ok ? 0 : 1;
}
