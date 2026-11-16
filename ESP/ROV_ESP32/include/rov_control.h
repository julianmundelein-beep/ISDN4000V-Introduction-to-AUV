// Hardware-unabhaengiger Regelungskern fuer das ROV (Stage 6).
// Wird von der Firmware (ESP32) UND vom Simulationstest am PC benutzt
// (test_host/sim_holds.cpp), damit die Logik ohne Becken pruefbar ist.
#pragma once
#include <math.h>
#include <stdint.h>

namespace rov {

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

inline float wrapDeg(float a) {
  while (a > 180.0f) a -= 360.0f;
  while (a < -180.0f) a += 360.0f;
  return a;
}

// ---------------------------------------------------------------------------
// MS5837: Umrechnung der Rohwerte nach Datenblatt (1. und 2. Ordnung).
// model 0 = MS5837-30BA (Kurs), 1 = MS5837-02BA.
// ---------------------------------------------------------------------------
inline void ms5837Compensate(const uint16_t C[8], uint32_t D1, uint32_t D2, int model,
                             float &mbar, float &tempC) {
  int64_t dT = (int64_t)D2 - (int64_t)C[5] * 256;
  int64_t TEMP = 2000 + dT * C[6] / 8388608LL;
  int64_t SENS, OFF, SENSi = 0, OFFi = 0, Ti = 0;
  if (model == 1) {
    SENS = (int64_t)C[1] * 65536LL + ((int64_t)C[3] * dT) / 128LL;
    OFF = (int64_t)C[2] * 131072LL + ((int64_t)C[4] * dT) / 64LL;
    if (TEMP < 2000) {
      Ti = (11 * dT * dT) / 34359738368LL;
      OFFi = (31 * (TEMP - 2000) * (TEMP - 2000)) / 8;
      SENSi = (63 * (TEMP - 2000) * (TEMP - 2000)) / 32;
    }
  } else {
    SENS = (int64_t)C[1] * 32768LL + ((int64_t)C[3] * dT) / 256LL;
    OFF = (int64_t)C[2] * 65536LL + ((int64_t)C[4] * dT) / 128LL;
    if (TEMP < 2000) {
      Ti = (3 * dT * dT) / 8589934592LL;
      OFFi = (3 * (TEMP - 2000) * (TEMP - 2000)) / 2;
      SENSi = (5 * (TEMP - 2000) * (TEMP - 2000)) / 8;
      if (TEMP < -1500) {
        OFFi += 7 * (TEMP + 1500) * (TEMP + 1500);
        SENSi += 4 * (TEMP + 1500) * (TEMP + 1500);
      }
    } else {
      Ti = (2 * dT * dT) / 137438953472LL;
      OFFi = ((TEMP - 2000) * (TEMP - 2000)) / 16;
    }
  }
  int64_t OFF2 = OFF - OFFi;
  int64_t SENS2 = SENS - SENSi;
  TEMP -= Ti;
  if (model == 1) {
    int64_t P = (((int64_t)D1 * SENS2) / 2097152LL - OFF2) / 32768LL;  // 0,01 mbar
    mbar = (float)P / 100.0f;
  } else {
    int64_t P = (((int64_t)D1 * SENS2) / 2097152LL - OFF2) / 8192LL;   // 0,1 mbar
    mbar = (float)P / 10.0f;
  }
  tempC = (float)TEMP / 100.0f;
}

// CRC4 ueber die PROM-Woerter C0..C6 (Datenblatt MS5837).
inline uint8_t ms5837Crc4(const uint16_t prom[8]) {
  uint16_t n[8];
  for (int i = 0; i < 8; i++) n[i] = prom[i];
  uint16_t rem = 0;
  n[0] = n[0] & 0x0FFF;
  n[7] = 0;
  for (uint8_t i = 0; i < 16; i++) {
    if (i % 2 == 1) rem ^= (uint16_t)(n[i >> 1] & 0x00FF);
    else rem ^= (uint16_t)(n[i >> 1] >> 8);
    for (uint8_t b = 8; b > 0; b--) {
      if (rem & 0x8000) rem = (uint16_t)((rem << 1) ^ 0x3000);
      else rem = (uint16_t)(rem << 1);
    }
  }
  return (uint8_t)((rem >> 12) & 0x000F);
}

// ---------------------------------------------------------------------------
// Lage: Komplementaerfilter (SLAM-Lab). Gyro fuer schnelle Aenderungen,
// Schwerkraftrichtung fuer die langfristige Lage. Zeitkonstante statt festem
// Faktor, damit das Ergebnis nicht von der Abtastrate abhaengt
// (tau = 0,5 s entspricht alpha = 0,98 bei 100 Hz wie im Kurs).
// Der Beschleunigungssensor wird nur beruecksichtigt, wenn er nahe 1 g misst
// (sonst stoert die Eigenbewegung).
// ---------------------------------------------------------------------------
struct Attitude {
  float rollDeg = 0, pitchDeg = 0, yawDeg = 0;
  float yawRateDps = 0;  // Drehrate um die Hochachse, Vorzeichen wie yawDeg
  float tau = 0.5f;
  float yawSign = 1.0f;  // +1/-1 je nach Einbaulage der IMU (YAWCAL)
  bool started = false;

  void reset() { rollDeg = pitchDeg = yawDeg = yawRateDps = 0; started = false; }

  void update(const float acc[3], const float gyroDps[3], float dt) {
    const float RAD = 57.29578f;
    float accRoll = atan2f(acc[1], acc[2]) * RAD;
    float accPitch = atan2f(-acc[0], sqrtf(acc[1] * acc[1] + acc[2] * acc[2])) * RAD;
    if (!started) {
      rollDeg = accRoll;
      pitchDeg = accPitch;
      started = true;
    }
    if (dt <= 0.0f || dt > 0.2f) return;
    float norm = sqrtf(acc[0] * acc[0] + acc[1] * acc[1] + acc[2] * acc[2]);
    bool accValid = fabsf(norm - 9.80665f) < 1.5f;
    float alpha = tau / (tau + dt);
    float rollGyro = rollDeg + gyroDps[0] * dt;
    float pitchGyro = pitchDeg + gyroDps[1] * dt;
    if (accValid) {
      rollDeg = alpha * rollGyro + (1.0f - alpha) * accRoll;
      pitchDeg = alpha * pitchGyro + (1.0f - alpha) * accPitch;
    } else {
      rollDeg = rollGyro;
      pitchDeg = pitchGyro;
    }
    // Gierrate aus den Koerperraten (bei Schraeglage korrigiert)
    float sr = sinf(rollDeg / RAD), cr = cosf(rollDeg / RAD), cp = cosf(pitchDeg / RAD);
    if (fabsf(cp) < 0.2f) cp = cp < 0 ? -0.2f : 0.2f;
    yawRateDps = yawSign * (gyroDps[1] * sr + gyroDps[2] * cr) / cp;
    yawDeg = wrapDeg(yawDeg + yawRateDps * dt);
  }
};

// ---------------------------------------------------------------------------
// Tiefe + Sinkgeschwindigkeit aus dem (verrauschten) Drucksensor:
// Alpha-Beta-Filter. z positiv nach unten.
// ---------------------------------------------------------------------------
struct DepthFilter {
  float z = 0, vz = 0;
  float alpha = 0.35f, beta = 0.05f;
  bool started = false;

  void reset() { started = false; vz = 0; }

  void update(float zMeas, float dt) {
    if (!started || dt <= 0.0f || dt > 1.0f) {
      z = zMeas;
      vz = 0;
      started = true;
      return;
    }
    float pred = z + vz * dt;
    float r = zMeas - pred;
    z = pred + alpha * r;
    vz = vz + beta * r / dt;
  }
};

struct PidGains {
  float kp, ki, kd;
};

// ---------------------------------------------------------------------------
// Halte-Regler fuer eine Achse (Tiefe oder Kurs) mit Pilot-Vorrang:
// - Stick ausgelenkt  -> Pilot steuert direkt, Regler pausiert.
// - Stick losgelassen -> kurz abbremsen, dann aktuelle Lage als neues Ziel.
// Ausgabe und Pilot in Befehlseinheiten (-1000..1000).
// ---------------------------------------------------------------------------
struct HoldAxis {
  PidGains g{0, 0, 0};
  bool on = false;
  float target = 0;         // gewuenschter Wert
  float setpoint = 0;       // laeuft dem Ziel mit begrenzter Geschwindigkeit nach
  float slew = 0;           // max. Aenderung des Sollwerts pro Sekunde (0 = sofort)
  float integ = 0;
  float outLimit = 800;     // Regler nutzt hoechstens 80 % des Befehlsbereichs
  float forceLimit = 600;   // groesste angeforderte Kraft (-1000..1000)
  float integLimit = 350;   // Anteil des I-Glieds (Krafteinheiten)
  float dbComp = 40;        // Ausgleich der ESC-Totzone (Befehlseinheiten)
  float expo = 1.5f;        // Schub ~ Befehl^expo (Propeller: 1,4 bis 2); 1 = keine Linearisierung
  float pilotDeadband = 60;
  float settleRate = 0;     // unterhalb dieser Geschwindigkeit wird das Ziel uebernommen
  float settleMax = 0.6f;   // spaetestens nach dieser Zeit (s)
  float lagLimit = 0;       // Sollwert wartet, wenn der Fehler groesser ist (0 = aus)
  float slewAccel = 0;      // Abbremsen des Sollwerts vor dem Ziel (Einheit/s^2, 0 = hart)
  float setpointRate = 0;   // aktuelle Geschwindigkeit des Sollwerts
  float integDeadzone = 0;  // I-Glied ruht bei kleinerem Fehler (gegen Pendeln um die ESC-Totzone)
  bool overriding = false;
  float settleT = 0;
  bool angular = false;     // true: Fehler auf +-180 Grad wickeln
  float lastOut = 0;

  // Regler einschalten und den aktuellen Wert halten.
  void enable(float current) {
    on = true;
    target = setpoint = current;
    integ = 0;
    overriding = false;
  }
  // Regler einschalten und ein neues Ziel anfahren (Sollwert startet beim aktuellen Wert).
  void enableAt(float newTarget, float current) {
    if (!on) integ = 0;
    on = true;
    target = newTarget;
    setpoint = current;
    overriding = false;
  }
  void disable() {
    on = false;
    integ = 0;
    overriding = false;
    lastOut = 0;
  }

  // Reglerausgang = gewuenschte Kraft (-1000..1000). Umrechnung in den Befehl:
  // Totzone ueberspringen (stetig um Null) und die Schubkennlinie umkehren,
  // damit doppelte Kraftanforderung auch etwa doppelten Schub ergibt.
  float shape(float force) const {
    float f = clampf(fabsf(force) / 1000.0f, 0.0f, 1.0f);
    float lin = expo > 1.0f ? powf(f, 1.0f / expo) : f;
    float u = dbComp * clampf(fabsf(force) / 25.0f, 0.0f, 1.0f) + (1000.0f - dbComp) * lin;
    u = clampf(u, 0.0f, outLimit);
    return force < 0 ? -u : u;
  }

  // errSign: +1, wenn positiver Ausgang den Messwert verkleinert (Tiefe: Schub
  // nach oben verringert z), -1, wenn er ihn vergroessert (Kurs).
  float update(float pilot, float value, float rate, float dt, float errSign) {
    if (!on) {
      lastOut = pilot;
      return pilot;
    }
    if (dt <= 0.0f) return lastOut;
    if (fabsf(pilot) > pilotDeadband) {
      overriding = true;
      settleT = 0;
      lastOut = pilot;
      return pilot;
    }
    if (overriding) {
      settleT += dt;
      target = setpoint = value;
      if (fabsf(rate) < settleRate || settleT >= settleMax) {
        overriding = false;
      }
      lastOut = shape(errSign * g.kd * rate + integ);  // abbremsen, I-Anteil behalten
      return lastOut;
    }
    // Sollwert als Bewegungsprofil zum Ziel fuehren: hoechstens "slew", vor dem
    // Ziel sanft abbremsen. Der Sollwert wartet, wenn das ROV nicht folgen kann.
    float toGo = target - setpoint;
    if (angular) toGo = wrapDeg(toGo);
    float e = value - setpoint;
    if (angular) e = wrapDeg(e);
    setpointRate = 0;
    if (fabsf(toGo) > 1e-4f && (lagLimit <= 0 || fabsf(e) < lagLimit)) {
      float speed = slew > 0 ? slew : fabsf(toGo) / dt;
      if (slewAccel > 0) {
        float brake = sqrtf(2.0f * slewAccel * fabsf(toGo));
        if (brake < speed) speed = brake;
      }
      float step = clampf(toGo, -speed * dt, speed * dt);
      setpoint += step;
      setpointRate = step / dt;
      if (angular) setpoint = wrapDeg(setpoint);
      e = value - setpoint;
      if (angular) e = wrapDeg(e);
    }
    // D-Glied wirkt auf die Abweichung vom Profil, nicht auf die Bewegung selbst
    float u = errSign * (g.kp * e + g.kd * (rate - setpointRate)) + integ;
    float uClamped = clampf(u, -forceLimit, forceLimit);
    // I-Glied nur weiterzaehlen, solange der Ausgang nicht begrenzt ist (Anti-Windup)
    if (fabsf(e) > integDeadzone && (u == uClamped || (e * errSign * integ) < 0)) {
      integ = clampf(integ + errSign * g.ki * e * dt, -integLimit, integLimit);
    }
    lastOut = shape(uClamped);
    return lastOut;
  }
};

}  // namespace rov
