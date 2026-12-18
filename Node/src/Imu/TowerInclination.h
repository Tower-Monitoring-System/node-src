#pragma once
#include "ComplementaryFilter/ComplementaryFilter.h"
#include "KalmanFilter/KalmanFilter.h"
#include "MovingAverageFilter/MovingAverageFilter.h"
#include "SensorCalibration/SensorCalibration.h"
#include "TiltCalculator/TiltCalculator.h"

namespace nodeimu {

enum class InclinationState : uint8_t {
  SensorUnavailable, InvalidAcceleration, Dynamic, Gap, WarmingUp, UndefinedGravity, Ready
};

struct Inclination {
  imu::Angles absolute;
  imu::Vec3 gravity;
  InclinationState state = InclinationState::SensorUnavailable;
  bool valid() const { return state == InclinationState::Ready; }
};

class TowerInclination {
 public:
  explicit TowerInclination(bool useComplementary = config::kUseComplementaryGravity)
      : useComplementary_(useComplementary) {}
  Inclination update(const imu::Sample& sample, const imu::CalibrationData& calibration);
  void interrupt();

 private:
  const bool useComplementary_;
  imu::ComplementaryFilter complementary_{config::kComplementaryAlpha};
  imu::KalmanFilter kalman_{config::kStandaloneGravityKalman};
  imu::MovingAverageFilter average_;
  imu::Vec3 lastPublishedGravity_;
  int64_t lastSampleUs_ = -1, lastGravityUs_ = -1;
  uint32_t lastSequence_ = 0;

  void updateGravity(const imu::Sample& sample, const imu::CalibrationData& calibration,
                     int64_t elapsed, bool gap, bool briefGap, Inclination& out);
};

float legacyPitch(const Inclination& estimate);
} // namespace nodeimu
