#pragma once
#include "NodeImuSettings.h"

namespace nodeimu {
struct Inclination {
  imu::Angles absolute;
  imu::Angles relative;
  imu::Vec3 gravity;
  imu::Vec3 linearAcceleration{NAN, NAN, NAN};
  float yawDegrees = NAN;
  float vibrationG = NAN;
  imu::StageState state = imu::StageState::SensorUnavailable;
  bool valid = false;
  bool vibrating = false;
  bool alarm = false;
  bool baselineValid = false;
};

class TowerInclination {
 public:
  Inclination update(const imu::Sample& sample, const imu::CalibrationData& calibration);
  void interrupt();
  bool startBaseline(int64_t nowUs);
  bool takeCompletedBaseline(imu::Baseline& baseline);
  void setCommissionedBaseline(const imu::Baseline& baseline) { commissioned_ = baseline; }
  imu::BaselineProgress baselineProgress() const { return progress_; }
  const imu::InclinationFrame& referenceFrame() const { return frame_; }

 private:
  const imu::tilt::Mounting mounting_{config::kMountingX, config::kMountingY, config::kMountingZ};
  imu::InclinationPipeline pipeline_;
  imu::InclinationFrame frame_;
  imu::Baseline commissioned_;
  imu::BaselineProgress progress_;
  imu::MovingAverageFilter vibrationMean_;
  imu::Vec3 heading_;
  int64_t lastGyroUs_ = -1, alarmSinceUs_ = -1;
  bool gyroContinuous_ = false, vibrating_ = false, alarm_ = false;

  float updateYaw(const imu::Sample& sample, imu::Vec3 gyro, bool gyroValid);
  void updateVibration(Inclination& inclination, imu::Vec3 acceleration, imu::Vec3 gyro);
  void updateAlarm(float tilt, int64_t timeUs);
};

float legacyPitch(const Inclination& estimate);
} // namespace nodeimu
