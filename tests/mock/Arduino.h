#pragma once
#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <cmath>
#include <string>
#include "freertos/task.h"

using std::isfinite;
using std::min;

constexpr uint8_t LOW = 0, HIGH = 1, INPUT = 0, OUTPUT = 1;

namespace mock {
inline uint8_t pinLevel[40]{};
inline uint32_t adcMilliVolts[40]{};
inline uint32_t adcBlockedUntil = 0;
inline bool wifiActive = false;
inline std::string radioInput, radioOutput;
inline size_t radioCursor = 0;
inline unsigned adcReads = 0;
inline std::string serialInput, serialOutput;
inline size_t serialCursor = 0;
}

inline void pinMode(uint8_t, uint8_t) {}
inline int digitalRead(uint8_t pin) { return mock::pinLevel[pin]; }
inline void digitalWrite(uint8_t pin, uint8_t level) { mock::pinLevel[pin] = level; }
inline uint32_t millis() { return mock::clockMs; }
inline uint32_t micros() { return millis() * 1000; }
inline void yield() {}

class HardwareSerial {
 public:
  explicit HardwareSerial(int uart) : radio_(uart == 2) {}
  void begin(unsigned) {}
  int available() const {
    return radio_ ? int(mock::radioInput.size() - mock::radioCursor)
                  : int(mock::serialInput.size() - mock::serialCursor);
  }
  int read() const {
    if (!available()) return -1;
    return static_cast<uint8_t>(radio_ ? mock::radioInput[mock::radioCursor++]
                                       : mock::serialInput[mock::serialCursor++]);
  }
  int availableForWrite() const { return 128; }
  size_t write(const uint8_t* data, size_t size) {
    auto& output = radio_ ? mock::radioOutput : mock::serialOutput;
    output.append(reinterpret_cast<const char*>(data), size);
    return size;
  }
  template <typename... Args>
  void printf(const char*, Args...) {}
  template <typename... Args>
  void print(Args...) {}
  template <typename... Args>
  void println(Args...) {}
 private:
  bool radio_;
};

inline HardwareSerial Serial(0);
