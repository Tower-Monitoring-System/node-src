#pragma once
#include "ComplementaryFilter/ComplementaryFilter.h"
#include "KalmanFilter/KalmanFilter.h"
#include "MovingAverageFilter/MovingAverageFilter.h"
#include "SensorCalibration/SensorCalibration.h"
#include "TiltCalculator/TiltCalculator.h"

namespace nodeimu {
constexpr float kAlarmEnterDeg = 1.00f;
constexpr float kAlarmExitDeg = 0.70f;
constexpr int64_t kAlarmPersistenceUs = 2000000;

struct Inclination {
  imu::Angles absolute;
  imu::Angles relative;
  imu::Vec3 gravity;
  imu::Vec3 standaloneGravity;
  imu::Vec3 linearAcceleration{NAN, NAN, NAN};
  float yawDegrees = NAN;
  float vibrationG = NAN;
  bool valid = false;
  bool vibrating = false;
  bool alarm = false;
  unsigned baselineSamples = 0;
};

class TowerInclination {
 public:
  Inclination update(const imu::Sample& sample, const imu::CalibrationData& calibration);
  void interrupt();

 private:
  const imu::tilt::Mounting mounting_{config::kMountingX, config::kMountingY, config::kMountingZ};
  imu::KalmanFilter kalman_{config::kStandaloneGravityKalman};
  imu::ComplementaryFilter complementary_{config::kComplementaryAlpha};
  imu::MovingAverageFilter meanX_, meanY_, meanZ_, vibrationMean_;
  imu::Vec3 heading_, baseline_, gravityAnchor_, finalAnchor_;
  imu::Angles baselineAngles_;
  double sumX_ = 0, sumY_ = 0, sumZ_ = 0;
  int64_t lastUs_ = -1, lastGravityUs_ = -1, lastGyroUs_ = -1, alarmSinceUs_ = -1;
  uint32_t lastSequence_ = 0;
  unsigned baselineCount_ = 0;
  bool gyroContinuous_ = false, vibrating_ = false, alarm_ = false;

  void breakOutput();
  float updateYaw(imu::Vec3 gravity, imu::Vec3 gyro, float seconds);
  void updateBaseline(imu::Vec3 gravity, imu::Vec3 acceleration, imu::Vec3 gyro);
  void updateAlarm(float tilt, int64_t timeUs);
};

float legacyPitch(const Inclination& estimate);
} // namespace nodeimu
