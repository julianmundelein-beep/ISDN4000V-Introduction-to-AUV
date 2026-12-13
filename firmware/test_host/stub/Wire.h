#pragma once
#include "Arduino.h"
#include "../../include/rov_control.h"

namespace stub {
// Rohwerte, die der simulierte MS5837 fuer den aktuellen Druck liefert:
// D2 aus der Temperatur, D1 per Intervallsuche ueber die Datenblattformel.
inline void baroRawFor(double mbar, double tC, uint32_t &d1, uint32_t &d2) {
  double dT = (tC * 100.0 - 2000.0) * 8388608.0 / prom[6];
  d2 = (uint32_t)llround(dT + prom[5] * 256.0);
  uint32_t lo = 0, hi = 0xFFFFFF;
  for (int i = 0; i < 26; i++) {
    uint32_t mid = lo + (hi - lo) / 2;
    float p, t;
    rov::ms5837Compensate(prom, mid, d2, baroModel, p, t);
    if (p < mbar) lo = mid; else hi = mid;
  }
  d1 = hi;
}
inline uint8_t imuReg = 0, baroLast = 0;
inline uint64_t baroReadyUs = 0;
inline uint32_t baroResult = 0;
inline bool baroIsProm = false;
inline int baroPromIdx = 0;
inline long i2cWrites = 0;

inline bool busWrite(uint8_t addr, const std::vector<uint8_t> &tx) {
  i2cWrites++;
  if (addr == 0x40) return true;
  if (addr == 0x68 && imuPresent) {
    if (!tx.empty()) imuReg = tx[0];
    return true;
  }
  if (addr == 0x76 && baroPresent) {
    if (tx.empty()) return true;
    uint8_t c = tx[0];
    if (c == 0x1E) {
      // CRC ins PROM-Wort 0 eintragen
      prom[0] = 0;
      prom[0] = (uint16_t)(rov::ms5837Crc4(prom) << 12);
    } else if (c >= 0xA0 && c <= 0xAE) {
      baroIsProm = true;
      baroPromIdx = (c - 0xA0) / 2;
    } else if (c >= 0x40 && c <= 0x5A) {
      static const double conv[6] = {0.60, 1.17, 2.28, 4.54, 9.04, 18.08};
      baroReadyUs = nowUs + (uint64_t)(conv[(c & 0x0F) / 2] * 1000.0);
      uint32_t d1, d2;
      baroRawFor(pressureMbar, tempC, d1, d2);
      baroResult = (c & 0x10) ? d2 : d1;
    } else if (c == 0x00) {
      baroIsProm = false;
    }
    return true;
  }
  return false;
}

inline std::deque<uint8_t> busRead(uint8_t addr, int n) {
  std::deque<uint8_t> r;
  if (addr == 0x68 && imuPresent) {
    for (int i = 0; i < n; i++) {
      uint8_t reg = (uint8_t)(imuReg + i);
      uint8_t v = 0;
      if (reg == 0x75) v = 0x68;
      else if (reg >= 0x3B && reg <= 0x48) {
        int k = reg - 0x3B;
        int16_t raw = 0;
        if (k < 6) raw = (int16_t)llround(accelG[k / 2] * 16384.0);
        else if (k >= 8) raw = (int16_t)llround((gyroDps[(k - 8) / 2] + gyroBiasDps[(k - 8) / 2]) * 131.0);
        v = (k % 2 == 0) ? (uint8_t)(raw >> 8) : (uint8_t)(raw & 0xFF);
      }
      r.push_back(v);
    }
  } else if (addr == 0x76 && baroPresent) {
    if (baroIsProm) {
      r.push_back((uint8_t)(prom[baroPromIdx] >> 8));
      r.push_back((uint8_t)(prom[baroPromIdx] & 0xFF));
    } else {
      uint32_t v = nowUs >= baroReadyUs ? baroResult : 0;  // zu frueh gelesen -> 0
      r.push_back((uint8_t)(v >> 16));
      r.push_back((uint8_t)(v >> 8));
      r.push_back((uint8_t)v);
    }
    while ((int)r.size() > n) r.pop_back();
  }
  return r;
}
}  // namespace stub

struct TwoWire {
  uint8_t addr = 0;
  std::vector<uint8_t> tx;
  std::deque<uint8_t> rx;
  void begin(int = 0, int = 0) {}
  void setClock(long) {}
  void setTimeOut(int) {}
  void beginTransmission(int a) { addr = (uint8_t)a; tx.clear(); }
  size_t write(int b) { tx.push_back((uint8_t)b); return 1; }
  uint8_t endTransmission(bool = true) { return stub::busWrite(addr, tx) ? 0 : 2; }
  uint8_t requestFrom(int a, int n) { rx = stub::busRead((uint8_t)a, n); return (uint8_t)rx.size(); }
  int read() {
    if (rx.empty()) return 0;
    uint8_t v = rx.front();
    rx.pop_front();
    return v;
  }
};
inline TwoWire Wire;
