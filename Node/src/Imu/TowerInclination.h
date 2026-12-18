#pragma once
#include "NodeImuSettings.h"

namespace nodeimu {
struct Inclination {
  imu::Angles absolute;
  imu::Vec3 gravity;
  float yawDegrees = NAN;
  imu::StageState state = imu::StageState::SensorUnavailable;
  bool valid = false;
};

class TowerInclination {
 public:
  Inclination update(const imu::Sample& sample, const imu::CalibrationData& calibration);
  void interrupt();

 private:
  const imu::tilt::Mounting mounting_{config::kMountingX, config::kMountingY, config::kMountingZ};
  imu::InclinationPipeline pipeline_;
  imu::Vec3 heading_;
  int64_t lastGyroUs_ = -1;
  bool gyroContinuous_ = false;

  float updateYaw(const imu::Sample& sample, imu::Vec3 gyro, bool gyroValid,
                  imu::Vec3 gravity, bool gap);
};

float legacyPitch(const Inclination& estimate);
} // namespace nodeimu
