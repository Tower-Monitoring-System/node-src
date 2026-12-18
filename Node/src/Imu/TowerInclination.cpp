#include "TowerInclination.h"

namespace nodeimu {
namespace {
using imu::Vec3;
namespace tilt = imu::tilt;
constexpr float kDegreesPerRadian = 57.29577951308232f;
constexpr uint32_t kMaxRecoverySlots = 5;
constexpr float kMaxRecoveryChord = 0.0174531f; // Unit-vector distance for a 1 degree change.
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
  if (!imu::hasAcceleration(sample.status)) {
    gyroContinuous_ = false;
    if (sample.status == imu::SampleStatus::I2cError || sample.status == imu::SampleStatus::NotReady)
      return out;
    average_.reset();
    if (sample.status == imu::SampleStatus::Saturated) out.state = InclinationState::InvalidAcceleration;
    return out;
  }

  const bool haveSample = lastSampleUs_ >= 0;
  const int64_t elapsed = haveSample ? sample.timeUs - lastSampleUs_ : config::kSampleIntervalUs;
  const uint32_t slots = sample.sequence - lastSequence_;
  if (haveSample && (elapsed <= 0 || slots == 0)) {
    average_.reset();
    gyroContinuous_ = false;
    out.state = InclinationState::Gap;
    return out;
  }
  const bool gap = haveSample && (slots != 1 || elapsed > 3 * config::kSampleIntervalUs / 2);
  const bool briefGap = gap && slots <= kMaxRecoverySlots &&
                        elapsed <= kMaxRecoverySlots * config::kSampleIntervalUs;
  lastSampleUs_ = sample.timeUs;
  lastSequence_ = sample.sequence;
  updateGravity(sample, calibration.accel, gap, briefGap, out);
  out.yawDegrees = updateYaw(sample, calibration, out.gravity, gap);
  return out;
}

void TowerInclination::updateGravity(const imu::Sample& sample, const imu::AccelCalibration& calibration,
                                    bool gap, bool briefGap, Inclination& out) {
  const Vec3 a = kMounting.apply(calibration.apply(sample.accelerationG));
  const float norm = imu::magnitude(a);
  if (!isfinite(norm) || fabsf(norm - 1.0f) > config::kGravityToleranceG) {
    average_.reset();
    out.state = isfinite(norm) ? InclinationState::Dynamic : InclinationState::InvalidAcceleration;
    return;
  }

  const float invNorm = 1.0f / norm;
  const Vec3 gravity{a.x * invNorm, a.y * invNorm, a.z * invNorm};
  bool resume = false;
  if (briefGap && average_.ready() && tilt::hasDirection(lastPublishedGravity_)) {
    // Keep the established window only when a fresh sample confirms the previous pose.
    const float dx = gravity.x - lastPublishedGravity_.x, dy = gravity.y - lastPublishedGravity_.y;
    const float dz = gravity.z - lastPublishedGravity_.z;
    resume = dx * dx + dy * dy + dz * dz <= kMaxRecoveryChord * kMaxRecoveryChord;
  }
  const bool rebuild = gap && !resume;
  if (rebuild) {
    average_.reset();
    out.state = InclinationState::Gap;
  }
  if (lastGravityUs_ >= 0 && !resume && sample.timeUs - lastGravityUs_ > config::kMaxFilterGapUs) {
    kalman_.reset();
    lastGravityUs_ = -1;
  }

  // Count elapsed periods from the last accepted gravity observation, including short gaps.
  const float periods = lastGravityUs_ >= 0
      ? (sample.timeUs - lastGravityUs_) / static_cast<float>(config::kSampleIntervalUs) : 1.0f;
  const Vec3 filtered = kalman_.update(gravity, periods);
  lastGravityUs_ = sample.timeUs;
  if (!tilt::hasDirection(filtered)) {
    average_.reset();
    if (!rebuild) out.state = InclinationState::UndefinedGravity;
    return;
  }

  const Vec3 mean = average_.update(filtered);
  if (rebuild) return;
  if (!average_.ready()) {
    out.state = InclinationState::WarmingUp;
    return;
  }
  const float meanNorm = imu::magnitude(mean);
  if (meanNorm < config::kMovingAverageMinResultant) {
    lastPublishedGravity_ = {};
    out.state = InclinationState::UndefinedGravity;
    return;
  }
  const float invMeanNorm = 1.0f / meanNorm;
  out.gravity = {mean.x * invMeanNorm, mean.y * invMeanNorm, mean.z * invMeanNorm};
  out.absolute = tilt::fromGravity(out.gravity);
  lastPublishedGravity_ = out.gravity;
  out.state = InclinationState::Ready;
}

void TowerInclination::interrupt() {
  kalman_.reset();
  average_.reset();
  lastSampleUs_ = lastGravityUs_ = lastGyroUs_ = -1;
  lastPublishedGravity_ = {};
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
