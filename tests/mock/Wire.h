#pragma once
#include <stddef.h>
#include <stdint.h>

class TwoWire {
 public:
  explicit TwoWire(uint8_t = 0) {}
  bool available = true;
  uint8_t respondingAddress = 0x69;
  int sda = -1, scl = -1;
  uint8_t registers[128]{};
  unsigned beginCalls = 0;
  void setTimeOut(uint16_t) {}
  bool begin(int data, int clock, uint32_t) { sda = data; scl = clock; ++beginCalls; return true; }
  void beginTransmission(uint8_t address) { address_ = address; writes_ = 0; }
  void write(uint8_t value) {
    if (writes_++ == 0) reg_ = value;
    else registers[reg_] = value;
  }
  uint8_t endTransmission(bool = true) const { return available && address_ == respondingAddress ? 0 : 2; }
  size_t requestFrom(uint8_t address, size_t size) {
    return available && address == respondingAddress && reg_ + size <= sizeof(registers) ? size : 0;
  }
  int read() { return registers[reg_++]; }
 private:
  uint8_t address_ = 0, reg_ = 0, writes_ = 0;
};

inline TwoWire Wire;
