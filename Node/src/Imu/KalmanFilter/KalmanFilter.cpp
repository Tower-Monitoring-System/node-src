#include "KalmanFilter.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace imu {

KalmanFilter::KalmanFilter(config::KalmanParameters noise) {
  configure(noise);
}

bool KalmanFilter::configure(config::KalmanParameters noise) {
  if (!noise.valid()) return false;
  noise_ = noise;
  reset();
  return true;
}

void KalmanFilter::reset() {
  gravity_ = {};
  covariance_ = gain_ = 0;
}

Vec3 KalmanFilter::update(Vec3 measurement, float elapsedPeriods) {
  if (!tilt::hasDirection(measurement) || !isfinite(elapsedPeriods) || elapsedPeriods <= 0) return {};
  if (!tilt::hasDirection(gravity_)) {
    gravity_ = measurement;
    covariance_ = noise_.r;
    return gravity_;
  }
  const double prior = covariance_ + static_cast<double>(noise_.q) * elapsedPeriods;
  gain_ = static_cast<float>(prior / (prior + noise_.r));
  // Isotropic tangent noise gives the same gain in every tangent direction.
  gravity_ = tilt::blendDirections(gravity_, measurement, gain_);
  covariance_ = gain_ * noise_.r;
  return gravity_;
}

} // namespace imu
