#pragma once
#include "Arduino.h"
class Preferences {
  std::string ns;
  std::string k(const char *key) const { return ns + "/" + key; }
 public:
  void begin(const char *name, bool = false) { ns = name; }
  void end() {}
  bool isKey(const char *key) { return stub::nvs.count(k(key)) > 0; }
  void clear() { stub::nvs.clear(); }
  template <typename T> T get(const char *key, T def) { return isKey(key) ? (T)stub::nvs[k(key)] : def; }
  int8_t getChar(const char *key, int8_t d = 0) { return get<int8_t>(key, d); }
  uint8_t getUChar(const char *key, uint8_t d = 0) { return get<uint8_t>(key, d); }
  int16_t getShort(const char *key, int16_t d = 0) { return get<int16_t>(key, d); }
  float getFloat(const char *key, float d = 0) { return get<float>(key, d); }
  void putChar(const char *key, int8_t v) { stub::nvs[k(key)] = v; }
  void putUChar(const char *key, uint8_t v) { stub::nvs[k(key)] = v; }
  void putShort(const char *key, int16_t v) { stub::nvs[k(key)] = v; }
  void putFloat(const char *key, float v) { stub::nvs[k(key)] = v; }
};
