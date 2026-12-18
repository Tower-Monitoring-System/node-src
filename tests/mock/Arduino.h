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
constexpr uint8_t ADC_0db = 0, ADC_11db = 3;

namespace mock {
inline uint8_t pinLevel[40]{};
inline uint32_t adcMilliVolts[40]{};
inline unsigned adcReads = 0;
inline std::string serialInput, serialOutput;
inline size_t serialCursor = 0;
}

inline void pinMode(uint8_t, uint8_t) {}
inline int digitalRead(uint8_t pin) { return mock::pinLevel[pin]; }
inline void digitalWrite(uint8_t pin, uint8_t level) { mock::pinLevel[pin] = level; }
inline void analogReadResolution(uint8_t) {}
inline void analogSetPinAttenuation(uint8_t, uint8_t) {}
inline uint16_t analogRead(uint8_t) { ++mock::adcReads; return 512; }
inline uint32_t analogReadMilliVolts(uint8_t pin) { return mock::adcMilliVolts[pin]; }
inline uint32_t millis() { return mock::clockMs; }
inline void yield() {}

class HardwareSerial {
 public:
  explicit HardwareSerial(int) {}
  void begin(unsigned) {}
  int available() const { return int(mock::serialInput.size() - mock::serialCursor); }
  int read() const { return available() ? mock::serialInput[mock::serialCursor++] : -1; }
  int availableForWrite() const { return 128; }
  size_t write(const uint8_t* data, size_t size) {
    mock::serialOutput.append(reinterpret_cast<const char*>(data), size);
    return size;
  }
  template <typename... Args>
  void printf(const char*, Args...) {}
  template <typename... Args>
  void print(Args...) {}
  template <typename... Args>
  void println(Args...) {}
};

inline HardwareSerial Serial(0);
