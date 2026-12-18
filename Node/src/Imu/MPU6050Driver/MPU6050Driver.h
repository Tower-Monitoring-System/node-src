#pragma once
#include <Wire.h>
#include "../ImuTypes.h"

namespace imu {

struct BusConfig {
  int sda, scl;
  uint32_t frequencyHz;
  uint16_t timeoutMs;
  uint8_t address, dlpf;
  int64_t retryUs;
};

class MPU6050Driver {
 public:
  MPU6050Driver(TwoWire& wire, const BusConfig& config);
  bool begin();
  Sample read(int64_t nowUs, uint32_t sequence);
  void reconfigure(uint8_t dlpf);
  bool connected() const { return connected_; }
  uint32_t errors() const { return errors_; }
  uint32_t busHz() const { return clockHz_; }
  uint8_t address() const { return address_; }
  uint8_t dlpf() const { return dlpf_; }

 private:
  enum class State : uint8_t { Probe, ResetWait, WakeWait, VerifyData, Run };
  bool probe();
  bool configureRegisters();
  bool writeReg(uint8_t reg, uint8_t value);
  bool readRegs(uint8_t reg, uint8_t* data, size_t length, bool countError = true);
  void retry(int64_t notBeforeUs);
  SampleStatus acquire(Sample& sample, bool checkConfig);

  TwoWire& wire_;
  const BusConfig config_;
  State state_ = State::Probe;
  bool busReady_ = false, connected_ = false;
  uint8_t address_ = 0, dlpf_, consecutiveFailures_ = 0;
  uint32_t errors_ = 0, clockHz_ = 0;
  int64_t nextActionUs_ = 0;
};

} // namespace imu
