// Minimaler Arduino-Ersatz fuer Tests am PC: virtuelle Uhr, Serial, I2C-Bus mit
// simuliertem MPU6050 und MS5837, Preferences im Speicher, PCA9685-Ausgaben.
#pragma once
#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <string>
#include <vector>

typedef uint8_t byte;
#define RAD_TO_DEG 57.295779513082320876798154814105
#define constrain(amt, low, high) ((amt) < (low) ? (low) : ((amt) > (high) ? (high) : (amt)))

namespace stub {
inline uint64_t nowUs = 1000;
inline std::function<void(double)> physics;  // wird bei jedem Zeitschritt aufgerufen
inline void advance(uint64_t us) {
  while (us > 0) {
    uint64_t step = std::min<uint64_t>(us, 500);
    nowUs += step;
    us -= step;
    if (physics) physics(step * 1e-6);
  }
}
// --- simulierte Messgroessen ---
inline double accelG[3] = {0, 0, 1};     // in g
inline double gyroDps[3] = {0, 0, 0};
inline double gyroBiasDps[3] = {0.4, -0.3, 0.2};
inline double pressureMbar = 1013.25;
inline double tempC = 24.0;
inline bool imuPresent = true, baroPresent = true;
inline uint16_t prom[8] = {0, 34982, 36352, 20328, 22354, 26646, 26146, 0};
inline int baroModel = 0;                // 0 = 30BA, 1 = 02BA
inline uint16_t pwmTicks[16] = {0};
inline std::map<std::string, double> nvs;
}  // namespace stub

inline unsigned long micros() { return (unsigned long)stub::nowUs; }
inline unsigned long millis() { return (unsigned long)(stub::nowUs / 1000); }
inline void delay(unsigned long ms) { stub::advance((uint64_t)ms * 1000); }
inline void delayMicroseconds(unsigned long us) { stub::advance(us); }

class String {
  std::string s;
 public:
  String() {}
  String(const char *c) : s(c ? c : "") {}
  String(const std::string &x) : s(x) {}
  void trim() {
    size_t a = s.find_first_not_of(" \t\r\n");
    size_t b = s.find_last_not_of(" \t\r\n");
    s = a == std::string::npos ? "" : s.substr(a, b - a + 1);
  }
  unsigned length() const { return (unsigned)s.size(); }
  const char *c_str() const { return s.c_str(); }
  bool equalsIgnoreCase(const char *o) const {
    std::string t(o);
    if (t.size() != s.size()) return false;
    for (size_t i = 0; i < t.size(); i++)
      if (tolower((unsigned char)t[i]) != tolower((unsigned char)s[i])) return false;
    return true;
  }
  bool operator==(const char *o) const { return s == o; }
  bool startsWith(const char *p) const { return s.rfind(p, 0) == 0; }
};

struct SerialStub {
  std::deque<char> in;
  std::string out;
  void begin(long) {}
  void setTimeout(int) {}
  int available() { return (int)in.size(); }
  int read() {
    if (in.empty()) return -1;
    char c = in.front();
    in.pop_front();
    return (unsigned char)c;
  }
  String readStringUntil(char t) {
    std::string r;
    while (!in.empty()) {
      char c = in.front();
      in.pop_front();
      if (c == t) break;
      r += c;
    }
    return String(r);
  }
  int printf(const char *f, ...) {
    char buf[512];
    va_list ap;
    va_start(ap, f);
    int n = vsnprintf(buf, sizeof(buf), f, ap);
    va_end(ap);
    out += buf;
    return n;
  }
  void print(const char *c) { out += c; }
  void println(const char *c) { out += c; out += "\n"; }
  void println() { out += "\n"; }
};
inline SerialStub Serial;
