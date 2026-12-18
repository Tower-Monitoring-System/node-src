#include "TowerInclination.h"

namespace nodeimu {
namespace {
using imu::Vec3;
namespace tilt = imu::tilt;
constexpr float kDegreesPerRadian = 57.29577951308232f;
constexpr tilt::Mounting kMounting{config::kMountingX, config::kMountingY, config::kMountingZ};
static_assert(kMounting.valid(), "Mounting must be a right-handed signed axis permutation");

Vec3 horizontal(Vec3 direction, Vec3 up) {
  const float projection = direction.x * up.x + direction.y * up.y + direction.z * up.z;
  return tilt::normalized({direction.x - projection * up.x, direction.y - projection * up.y,
                          direction.z - projection * up.z});
}
} // namespace

Inclination TowerInclination::update(const imu::Sample& sample, const imu::CalibrationData& calibration) {
  Inclination out;
  const auto previousSampleUs = lastSampleUs_;
  updateGravity(sample, calibration.accel, out);
  if (lastSampleUs_ != previousSampleUs)
    out.yawDegrees = updateYaw(sample, calibration, out.gravity, out.state == InclinationState::Gap);
  else
    gyroContinuous_ = false;
  return out;
}

void TowerInclination::updateGravity(const imu::Sample& sample, const imu::AccelCalibration& calibration,
                                    Inclination& out) {
  if (!imu::hasAcceleration(sample.status)) {
    average_.reset();
    if (sample.status == imu::SampleStatus::Saturated) out.state = InclinationState::InvalidAcceleration;
    return;
  }

  const bool haveSample = lastSampleUs_ >= 0;
  const int64_t elapsed = haveSample ? sample.timeUs - lastSampleUs_ : config::kSampleIntervalUs;
  if (haveSample && (elapsed <= 0 || sample.sequence == lastSequence_)) {
    average_.reset();
    out.state = InclinationState::Gap;
    return;
  }
  const bool gap = haveSample &&
      (sample.sequence - lastSequence_ != 1 || elapsed > 3 * config::kSampleIntervalUs / 2);
  if (gap) average_.reset();
  lastSampleUs_ = sample.timeUs;
  lastSequence_ = sample.sequence;
  if (lastGravityUs_ >= 0 && sample.timeUs - lastGravityUs_ > config::kMaxFilterGapUs) {
    kalman_.reset();
    lastGravityUs_ = -1;
  }

  const Vec3 a = kMounting.apply(calibration.apply(sample.accelerationG));
  const float norm = imu::magnitude(a);
  if (gap) out.state = InclinationState::Gap;
  if (!isfinite(norm) || fabsf(norm - 1.0f) > config::kGravityToleranceG) {
    average_.reset();
    if (!gap) out.state = isfinite(norm) ? InclinationState::Dynamic : InclinationState::InvalidAcceleration;
    return;
  }

  // Count elapsed periods from the last accepted gravity observation, including short gaps.
  const float periods = lastGravityUs_ >= 0
      ? (sample.timeUs - lastGravityUs_) / static_cast<float>(config::kSampleIntervalUs) : 1.0f;
  const float invNorm = 1.0f / norm;
  const Vec3 filtered = kalman_.update({a.x * invNorm, a.y * invNorm, a.z * invNorm}, periods);
  lastGravityUs_ = sample.timeUs;
  if (!tilt::hasDirection(filtered)) {
    average_.reset();
    if (!gap) out.state = InclinationState::UndefinedGravity;
    return;
  }

  const Vec3 mean = average_.update(filtered);
  if (gap) return;
  if (!average_.ready()) {
    out.state = InclinationState::WarmingUp;
    return;
  }
  const float meanNorm = imu::magnitude(mean);
  if (meanNorm < config::kMovingAverageMinResultant) {
    out.state = InclinationState::UndefinedGravity;
    return;
  }
  const float invMeanNorm = 1.0f / meanNorm;
  out.gravity = {mean.x * invMeanNorm, mean.y * invMeanNorm, mean.z * invMeanNorm};
  out.absolute = tilt::fromGravity(out.gravity);
  out.state = InclinationState::Ready;
}

void TowerInclination::interrupt() {
  kalman_.reset();
  average_.reset();
  lastSampleUs_ = lastGravityUs_ = lastGyroUs_ = -1;
  heading_ = {};
  gyroContinuous_ = false;
}

float TowerInclination::updateYaw(const imu::Sample& sample, const imu::CalibrationData& calibration,
                                  Vec3 gravity, bool gap) {
  if (sample.status != imu::SampleStatus::Valid || !calibration.gyroConfirmed ||
      sample.timeUs <= lastGyroUs_) {
    gyroContinuous_ = false;
    return NAN;
  }
  const auto bias = calibration.gyroBiasDps;
  const Vec3 gyro = kMounting.apply({sample.gyroDps.x - bias.x, sample.gyroDps.y - bias.y,
                                    sample.gyroDps.z - bias.z});
  if (!imu::finite(gyro)) {
    gyroContinuous_ = false;
    return NAN;
  }
  const int64_t elapsed = sample.timeUs - lastGyroUs_;
  if (lastGyroUs_ < 0 || elapsed > config::kMaxFilterGapUs) heading_ = {};
  const float dt = gyroContinuous_ && !gap && elapsed <= config::kMaxFilterGapUs ? elapsed * 1e-6f : 0;
  lastGyroUs_ = sample.timeUs;
  gyroContinuous_ = true;

  // Keep an established heading through short window refills, with no integration across missing slots.
  const bool haveHeading = tilt::hasDirection(heading_);
  if (haveHeading) heading_ = tilt::rotateGravity(heading_, gyro, dt);
  if (!tilt::hasDirection(gravity)) return NAN;

  heading_ = horizontal(haveHeading ? heading_ : Vec3{1, 0, 0}, gravity);
  if (!tilt::hasDirection(heading_)) return NAN;
  const float eastX = gravity.y * heading_.z - gravity.z * heading_.y;
  if (hypotf(eastX, heading_.x) <= 1e-4f) return NAN;
  return -atan2f(eastX, heading_.x) * kDegreesPerRadian;
}

float legacyPitch(const Inclination& estimate) {
  const float pitch = -estimate.absolute.pitch;
  if (estimate.gravity.z >= 0 || !isfinite(pitch)) return pitch;
  return pitch > 0 ? 180 - pitch : -180 - pitch;
}

} // namespace nodeimu
