#pragma once
#include "../Config.h"
#include "../ImuTypes.h"

namespace imu {

class KalmanFilter {
 public:
  explicit KalmanFilter(config::KalmanParameters noise);
  bool configure(config::KalmanParameters noise);
  void reset();
  Vec3 update(Vec3 measurement, float elapsedPeriods = 1.0f);
  float covariance() const { return covariance_; }
  float gain() const { return gain_; }

 private:
  config::KalmanParameters noise_ = config::kStandaloneGravityKalman;
  Vec3 gravity_;
  float covariance_ = 0, gain_ = 0;
};

} // namespace imu
