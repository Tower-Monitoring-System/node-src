#pragma once
#include "TowerInclination.h"

namespace nodeimu {
enum class BaselineState : uint8_t {
  Idle, WaitingStability, Collecting, Validating, Saving, Complete,
  Motion, SensorUnavailable, InvalidSample, Timeout, Cancelled, StorageError
};

struct BaselineSettings {
  uint32_t durationUs = 30000000;
  uint32_t timeoutUs = 45000000;
  uint16_t stableSamples = 50;
  float maxRateDps = 0.50f;
  float maxDirectionChord = 0.009f;
  float maxRawDeviationG = 0.016f;
  float maxAccelSdG = 0.005f;
  float maxGyroSdDps = 0.20f;
  float maxSegmentDriftChord = 0.001745329f; // Chord for 0.10 degrees.
};

struct BaselineRecord {
  imu::Angles angles; // X roll, Y legacy pitch, Z absolute spatial tilt.
  uint32_t samples = 0;
  uint32_t frame = 0;
  float temperatureC = NAN, minTemperatureC = NAN, maxTemperatureC = NAN;
};

struct BaselineView {
  BaselineRecord saved;
  BaselineState state = BaselineState::Idle;
  uint32_t collected = 0, target = 0;
  bool confirmed = false;

  bool active() const { return state >= BaselineState::WaitingStability && state <= BaselineState::Saving; }
};

class BaselineCapture {
 public:
  explicit BaselineCapture(BaselineSettings settings = {});
  void restore(BaselineRecord record) { saved_ = record; }
  bool start(int64_t now, bool available = true);
  void cancel();
  void restart();
  void clear() { restart(); saved_ = {}; }
  void observe(const imu::Sample& sample, const Inclination& filtered,
               const imu::CalibrationData& calibration, bool enabled, bool connected,
               bool calibrating, int64_t now);
  bool takeWrite(uint32_t frame, BaselineRecord& record);
  void finishWrite(bool written);
  BaselineView view(uint32_t frame) const;
  BaselineState state() const { return state_; }
  bool active() const { return state_ >= BaselineState::WaitingStability && state_ <= BaselineState::Saving; }

 private:
  struct Evidence {
    imu::Vec3 accelMean, gyroMean;
    float accelM2 = 0, gyroM2 = 0;
    uint32_t count = 0;
    void add(imu::Vec3 accel, imu::Vec3 gyro);
    bool quiet(const BaselineSettings& settings) const;
  };

  void resetStability();
  bool acceptSegment();
  void reject(BaselineState reason);
  const BaselineSettings settings_;
  const uint32_t target_;
  BaselineState state_ = BaselineState::Idle;
  BaselineRecord saved_, pending_;
  Evidence stability_, capture_, segment_;
  imu::Vec3 stableAnchor_, captureAnchor_, gravitySum_, firstSegmentDirection_;
  float temperatureC_ = NAN, minTemperatureC_ = NAN, maxTemperatureC_ = NAN;
  int64_t lastSeenUs_ = -1, lastEligibleUs_ = -1, deadline_ = 0, firstCollectedUs_ = -1;
  uint32_t lastSequence_ = 0;
};
} // namespace nodeimu
