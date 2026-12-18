#pragma once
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
  float yawDegrees = NAN;
  InclinationState state = InclinationState::SensorUnavailable;
  bool valid() const { return state == InclinationState::Ready; }
};

class TowerInclination {
 public:
  Inclination update(const imu::Sample& sample, const imu::CalibrationData& calibration);
  void interrupt();

 private:
  imu::KalmanFilter kalman_{config::kStandaloneGravityKalman};
  imu::MovingAverageFilter average_;
  imu::Vec3 lastPublishedGravity_;
  int64_t lastSampleUs_ = -1, lastGravityUs_ = -1;
  uint32_t lastSequence_ = 0;

  imu::Vec3 heading_;
  int64_t lastGyroUs_ = -1;
  bool gyroContinuous_ = false;

  void updateGravity(const imu::Sample& sample, const imu::AccelCalibration& calibration,
                     bool gap, bool briefGap, Inclination& out);
  float updateYaw(const imu::Sample& sample, const imu::CalibrationData& calibration,
                  imu::Vec3 gravity, bool gap);
};

float legacyPitch(const Inclination& estimate);
} // namespace nodeimu
