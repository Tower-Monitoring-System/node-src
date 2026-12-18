#include "TowerInclination.h"

namespace nodeimu {
namespace {
using imu::Vec3;
namespace tilt = imu::tilt;
constexpr uint32_t kMaxRecoverySlots = 5;
constexpr float kMaxRecoveryChord = 0.0174531f; // Unit-vector distance for a 1 degree change.
constexpr tilt::Mounting kMounting{config::kMountingX, config::kMountingY, config::kMountingZ};
static_assert(kMounting.valid(), "Mounting must be a right-handed signed axis permutation");
} // namespace

Inclination TowerInclination::update(const imu::Sample& sample, const imu::CalibrationData& calibration) {
  Inclination out;
  if (!imu::hasAcceleration(sample.status)) {
    if (sample.status == imu::SampleStatus::I2cError || sample.status == imu::SampleStatus::NotReady)
      return out;
    complementary_.reset();
    average_.reset();
    if (sample.status == imu::SampleStatus::Saturated) out.state = InclinationState::InvalidAcceleration;
    return out;
  }

  const bool haveSample = lastSampleUs_ >= 0;
  const int64_t elapsed = haveSample ? sample.timeUs - lastSampleUs_ : config::kSampleIntervalUs;
  const uint32_t slots = sample.sequence - lastSequence_;
  if (haveSample && (elapsed <= 0 || slots == 0)) {
    complementary_.reset();
    average_.reset();
    out.state = InclinationState::Gap;
    return out;
  }
  const bool gap = haveSample && (slots != 1 || elapsed > 3 * config::kSampleIntervalUs / 2);
  const bool briefGap = gap && slots <= kMaxRecoverySlots &&
                        elapsed <= kMaxRecoverySlots * config::kSampleIntervalUs;
  lastSampleUs_ = sample.timeUs;
  lastSequence_ = sample.sequence;
  updateGravity(sample, calibration, elapsed, gap, briefGap, out);
  return out;
}

void TowerInclination::updateGravity(const imu::Sample& sample, const imu::CalibrationData& calibration,
                                    int64_t elapsed, bool gap, bool briefGap, Inclination& out) {
  const Vec3 a = kMounting.apply(calibration.accel.apply(sample.accelerationG));
  const float norm = imu::magnitude(a);
  if (!isfinite(norm) || fabsf(norm - 1.0f) > config::kGravityToleranceG) {
    complementary_.reset();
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
  Vec3 observation = gravity;
  if (useComplementary_) {
    if (gap) complementary_.reset();
    if (calibration.gyroConfirmed && sample.status == imu::SampleStatus::Valid) {
      const auto& bias = calibration.gyroBiasDps;
      const auto& raw = sample.gyroDps;
      const Vec3 rate{raw.x - bias.x, raw.y - bias.y, raw.z - bias.z};
      constexpr float minRate = config::kComplementaryMinRateDps;
      const float speed2 = rate.x * rate.x + rate.y * rate.y + rate.z * rate.z;
      // Near stationarity, bypass the gyro to avoid integrating residual bias ahead of Kalman.
      if (isfinite(speed2) && speed2 > minRate * minRate) {
        const Vec3 fused = complementary_.update(gravity, kMounting.apply(rate), gap ? 0.0f : elapsed * 1e-6f);
        if (tilt::hasDirection(fused)) observation = fused;
        else complementary_.reset();
      } else {
        complementary_.reset();
      }
    } else {
      complementary_.reset();
    }
  }
  const Vec3 filtered = kalman_.update(observation, periods);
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
  complementary_.reset();
  kalman_.reset();
  average_.reset();
  lastSampleUs_ = lastGravityUs_ = -1;
  lastPublishedGravity_ = {};
}

float legacyPitch(const Inclination& estimate) {
  const float pitch = -estimate.absolute.pitch;
  if (estimate.gravity.z >= 0 || !isfinite(pitch)) return pitch;
  return pitch > 0 ? 180 - pitch : -180 - pitch;
}

} // namespace nodeimu
