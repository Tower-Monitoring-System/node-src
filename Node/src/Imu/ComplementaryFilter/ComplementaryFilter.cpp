#include "ComplementaryFilter.h"
#include "../Config.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace imu {

ComplementaryFilter::ComplementaryFilter(float alpha) : alpha_(config::kComplementaryAlpha) {
  configure(alpha);
}

bool ComplementaryFilter::configure(float alpha) {
  if (!isfinite(alpha) || alpha < 0 || alpha >= 1) return false;
  alpha_ = alpha;
  return true;
}

void ComplementaryFilter::reset() {
  gravity_ = {};
}

Vec3 ComplementaryFilter::update(Vec3 direction, Vec3 gyroRate, float dt) {
  if (!isfinite(dt) || dt < 0 || !finite(gyroRate)) return {};
  const bool measured = tilt::hasDirection(direction);
  if (!tilt::hasDirection(gravity_)) {
    if (measured) gravity_ = direction;
    return gravity_;
  }
  const Vec3 prediction = tilt::rotateGravity(gravity_, gyroRate, dt);
  if (!tilt::hasDirection(prediction)) return {};
  gravity_ = measured ? tilt::blendDirections(prediction, direction, 1 - alpha_) : prediction;
  return gravity_;
}

} // namespace imu
