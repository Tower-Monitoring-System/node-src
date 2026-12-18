#include "MPU6050Driver.h"

namespace imu {
namespace {

constexpr uint8_t kPower1 = 0x6b, kPower2 = 0x6c, kWhoAmI = 0x75;
constexpr uint8_t kSampleDivider = 0x19, kConfig = 0x1a, kGyroConfig = 0x1b;
constexpr uint8_t kAccelConfig = 0x1c, kInterruptEnable = 0x38, kInterruptStatus = 0x3a;
constexpr uint8_t kDataReady = 1;
constexpr unsigned kFrameSize = 15, kRecoveryBurstSize = kInterruptStatus - kSampleDivider + kFrameSize;
constexpr uint8_t kVerifyFailureLimit = 3, kRunFailureLimit = 4;
constexpr int64_t kResetWaitUs = 100000, kWakeWaitUs = 50000;

uint8_t sampleDivider(uint8_t dlpf) { return dlpf ? 9 : 79; }

bool acquisitionConfigMatches(const uint8_t* cfg, uint8_t dlpf) {
  return cfg[0] == sampleDivider(dlpf) && cfg[1] == dlpf && cfg[2] == 0 && cfg[3] == 0;
}

int16_t signedCounts(const uint8_t* p) {
  const int32_t value = (uint16_t(p[0]) << 8) | p[1];
  return static_cast<int16_t>(value < 32768 ? value : value - 65536);
}

} // namespace

MPU6050Driver::MPU6050Driver(TwoWire& wire, const BusConfig& config)
    : wire_(wire), config_(config), dlpf_(config.dlpf) {}

bool MPU6050Driver::begin() {
  if (config_.address != 0 && config_.address != 0x68 && config_.address != 0x69) return false;
  if (dlpf_ > 6) return false;
  wire_.setTimeOut(config_.timeoutMs);
  busReady_ = wire_.begin(config_.sda, config_.scl, config_.frequencyHz);
  if (!busReady_) return false;
  // Arduino Core 3.x creates I2C device handles lazily, even if the device NACKs.
  // Prepare both allowed addresses before the sampling task starts.
  uint8_t ignored;
  address_ = config_.address ? config_.address : 0x68;
  readRegs(kWhoAmI, &ignored, 1, false);
  if (!config_.address) {
    address_ = 0x69;
    readRegs(kWhoAmI, &ignored, 1, false);
  }
  address_ = 0;
  clockHz_ = config_.frequencyHz;
  return true;
}

bool MPU6050Driver::writeReg(uint8_t reg, uint8_t value) {
  wire_.beginTransmission(address_);
  wire_.write(reg);
  wire_.write(value);
  if (wire_.endTransmission() == 0) return true;
  ++errors_;
  return false;
}

bool MPU6050Driver::readRegs(uint8_t reg, uint8_t* data, size_t length, bool countError) {
  wire_.beginTransmission(address_);
  wire_.write(reg);
  if (wire_.endTransmission(false) != 0 || wire_.requestFrom(address_, length) != length) {
    if (countError) ++errors_;
    return false;
  }
  for (size_t i = 0; i < length; ++i) {
    const int value = wire_.read();
    if (value < 0) {
      if (countError) ++errors_;
      return false;
    }
    data[i] = static_cast<uint8_t>(value);
  }
  return true;
}

bool MPU6050Driver::probe() {
  address_ = config_.address ? config_.address : 0x68;
  uint8_t id = 0;
  const bool first = readRegs(kWhoAmI, &id, 1, config_.address != 0);
  if (first && id == 0x68) return true;
  if (config_.address) return false;
  address_ = 0x69;
  const bool second = readRegs(kWhoAmI, &id, 1, false);
  if (!first && !second) ++errors_;
  return second && id == 0x68;
}

bool MPU6050Driver::configureRegisters() {
  // A faster sensor ODR leaves phase margin between its independent clock and
  // the 50 Hz host poll. Each acquired frame still has to assert data-ready.
  uint8_t cfg[4], power[2], interrupt;
  return writeReg(kSampleDivider, sampleDivider(dlpf_)) && writeReg(kConfig, dlpf_) &&
         writeReg(kGyroConfig, 0) && writeReg(kAccelConfig, 0) &&
         writeReg(kInterruptEnable, kDataReady) && readRegs(kSampleDivider, cfg, sizeof(cfg)) &&
         acquisitionConfigMatches(cfg, dlpf_) &&
         readRegs(kPower1, power, sizeof(power)) && power[0] == 1 && power[1] == 0 &&
         readRegs(kInterruptEnable, &interrupt, 1) && interrupt == kDataReady;
}

void MPU6050Driver::reconfigure(uint8_t dlpf) {
  if (dlpf > 6) return;
  dlpf_ = dlpf;
  retry(0);
}

void MPU6050Driver::retry(int64_t notBeforeUs) {
  connected_ = false;
  state_ = State::Probe;
  consecutiveFailures_ = 0;
  nextActionUs_ = notBeforeUs;
}

SampleStatus MPU6050Driver::acquire(Sample& sample, bool checkConfig) {
  // Verify the resumed frame in one transfer so a second timeout cannot delay this slot.
  // A slower diagnostic bus checks INT_ENABLE alone to keep the burst within the same timeout.
  const bool checkFullConfig = checkConfig && clockHz_ >= 200000;
  const uint8_t firstRegister = checkFullConfig ? kSampleDivider : checkConfig ? kInterruptEnable : kInterruptStatus;
  const unsigned statusOffset = kInterruptStatus - firstRegister;
  uint8_t burst[kRecoveryBurstSize];
  if (!readRegs(firstRegister, burst, statusOffset + kFrameSize)) return SampleStatus::I2cError;
  if (checkConfig && (burst[kInterruptEnable - firstRegister] != kDataReady ||
                      (checkFullConfig && !acquisitionConfigMatches(burst, dlpf_)))) {
    return SampleStatus::Starting;
  }
  const uint8_t* frame = burst + statusOffset;
  if (!(frame[0] & kDataReady)) return SampleStatus::NotReady;
  for (size_t i = 0; i < 7; ++i) sample.counts[i] = signedCounts(frame + 1 + i * 2);
  const int16_t* v = sample.counts;
  sample.accelerationG = {v[0] / 16384.0f, v[1] / 16384.0f, v[2] / 16384.0f};
  sample.temperatureC = v[3] / 340.0f + 36.53f;
  sample.gyroDps = {v[4] / 131.0f, v[5] / 131.0f, v[6] / 131.0f};
  for (size_t i = 0; i < 3; ++i)
    if (v[i] <= -32760 || v[i] >= 32760) return SampleStatus::Saturated;
  for (size_t i = 4; i < 7; ++i)
    if (v[i] <= -32760 || v[i] >= 32760) return SampleStatus::GyroSaturated;
  return SampleStatus::Valid;
}

Sample MPU6050Driver::read(int64_t nowUs, uint32_t sequence) {
  Sample sample;
  sample.timeUs = nowUs;
  sample.sequence = sequence;
  if (!busReady_ || nowUs < nextActionUs_) {
    if (state_ != State::Probe) sample.status = SampleStatus::Starting;
    return sample;
  }

  switch (state_) {
    case State::Probe:
      if (!probe() || !writeReg(kPower1, 0x80)) {
        retry(nowUs + config_.retryUs);
        return sample;
      }
      state_ = State::ResetWait;
      nextActionUs_ = nowUs + kResetWaitUs;
      break;
    case State::ResetWait:
      if (!writeReg(kPower1, 1) || !writeReg(kPower2, 0)) {
        retry(nowUs + config_.retryUs);
        return sample;
      }
      state_ = State::WakeWait;
      nextActionUs_ = nowUs + kWakeWaitUs;
      break;
    case State::WakeWait:
      if (!configureRegisters()) {
        retry(nowUs + config_.retryUs);
        return sample;
      }
      state_ = State::VerifyData;
      nextActionUs_ = nowUs + 20000;
      break;
    case State::VerifyData:
    case State::Run: {
      const bool established = state_ == State::Run;
      sample.status = acquire(sample, established && consecutiveFailures_ != 0);
      if (hasAcceleration(sample.status) || sample.status == SampleStatus::Saturated) {
        state_ = State::Run;
        connected_ = true;
        consecutiveFailures_ = 0;
      } else if (sample.status == SampleStatus::Starting ||
                 ++consecutiveFailures_ >= (established ? kRunFailureLimit : kVerifyFailureLimit)) {
        // Give a previously running device one prompt probe. Failed probes still back off.
        retry(established ? nowUs : nowUs + config_.retryUs);
      }
      return sample;
    }
  }
  sample.status = SampleStatus::Starting;
  return sample;
}

} // namespace imu
