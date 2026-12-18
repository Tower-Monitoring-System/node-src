#include "BaselineCapture.h"

namespace nodeimu {
namespace {
using imu::Vec3;
constexpr int64_t kMaxSampleAgeUs = 100000;
constexpr int64_t kMaxCaptureGapUs = 50000;
constexpr int64_t kReadinessGraceUs = 160000;
constexpr imu::tilt::Mounting kMounting{config::kMountingX, config::kMountingY, config::kMountingZ};

Vec3 subtract(Vec3 v, Vec3 w) { return {v.x - w.x, v.y - w.y, v.z - w.z}; }
float dot(Vec3 v, Vec3 w) { return v.x*w.x + v.y*w.y + v.z*w.z; }

bool nearby(Vec3 v, Vec3 w, float limit) {
  const auto delta = subtract(v, w);
  return dot(delta, delta) <= limit * limit;
}

void updateMoment(Vec3 value, Vec3& mean, float& m2, float invCount) {
  const auto delta = subtract(value, mean);
  mean.x += delta.x * invCount;
  mean.y += delta.y * invCount;
  mean.z += delta.z * invCount;
  m2 += dot(delta, subtract(value, mean));
}
} // namespace

void BaselineCapture::Evidence::add(Vec3 accel, Vec3 gyro) {
  const float invCount = 1.0f / ++count;
  updateMoment(accel, accelMean, accelM2, invCount);
  updateMoment(gyro, gyroMean, gyroM2, invCount);
}

bool BaselineCapture::Evidence::quiet(const BaselineSettings& s) const {
  return accelM2 <= s.maxAccelSdG * s.maxAccelSdG * (count - 1) &&
         gyroM2 <= s.maxGyroSdDps * s.maxGyroSdDps * (count - 1);
}

BaselineCapture::BaselineCapture(BaselineSettings settings)
    : settings_(settings), target_(settings.durationUs / config::kSampleIntervalUs +
          (settings.durationUs % config::kSampleIntervalUs != 0)) {}

bool BaselineCapture::start(int64_t now, bool available) {
  if (active()) return false;
  capture_ = {};
  if (!available) {
    state_ = BaselineState::SensorUnavailable;
    return false;
  }
  if (!ready_ || now < lastEligibleUs_ || now - lastEligibleUs_ > kReadinessGraceUs) {
    resetStability();
    state_ = BaselineState::InvalidSample;
    return false;
  }
  state_ = BaselineState::WaitingStability;
  deadline_ = now + settings_.timeoutUs;
  firstCollectedUs_ = -1;
  gravitySum_ = {};
  return true;
}

void BaselineCapture::resetStability() {
  stability_ = {};
  lastEligibleUs_ = -1;
  ready_ = false;
}

void BaselineCapture::reject(BaselineState reason) {
  resetStability();
  if (active()) {
    capture_ = {};
    state_ = reason;
  }
}

void BaselineCapture::cancel() { reject(BaselineState::Cancelled); }

void BaselineCapture::restart() {
  resetStability();
  capture_ = {};
  state_ = BaselineState::Idle;
}

void BaselineCapture::observe(const imu::Sample& sample, const Inclination& filtered,
                              const imu::CalibrationData& cal, bool enabled, bool connected,
                              bool calibrating, int64_t now) {
  if (state_ == BaselineState::Saving) return;
  if (!enabled) { if (active() || stability_.count) cancel(); return; }
  if (active() && now >= deadline_) { reject(BaselineState::Timeout); return; }
  if (!connected || !cal.gyroConfirmed || calibrating) { reject(BaselineState::SensorUnavailable); return; }
  if (now < sample.timeUs || now - sample.timeUs > kMaxSampleAgeUs) {
    reject(BaselineState::InvalidSample);
    return;
  }
  const bool collecting = state_ == BaselineState::Collecting || state_ == BaselineState::Validating;
  const int64_t maxGapUs = collecting ? kMaxCaptureGapUs : kReadinessGraceUs;
  if (lastEligibleUs_ >= 0 && now - lastEligibleUs_ > maxGapUs) {
    const bool wasActive = active();
    reject(BaselineState::InvalidSample);
    if (wasActive) return;
  }
  if (lastSeenUs_ >= 0 && (sample.timeUs <= lastSeenUs_ || sample.sequence == lastSequence_)) return;
  lastSeenUs_ = sample.timeUs;
  lastSequence_ = sample.sequence;
  if (sample.status == imu::SampleStatus::I2cError || sample.status == imu::SampleStatus::NotReady) return;
  const Vec3 accel = kMounting.apply(cal.accel.apply(sample.accelerationG));
  const auto gyro = subtract(sample.gyroDps, cal.gyroBiasDps);
  const auto direction = imu::tilt::normalized(accel);
  if (sample.status != imu::SampleStatus::Valid || !imu::finite(gyro) || !imu::tilt::hasDirection(direction)) {
    reject(BaselineState::InvalidSample);
    return;
  }
  // Skip brief, marginal violations in the stability check. Collection uses the strict limits.
  constexpr float kReadinessMotionMargin = 2.0f;
  const float margin = collecting ? 1.0f : kReadinessMotionMargin;
  const float rate = imu::magnitude(gyro);
  if (rate > settings_.maxRateDps || filtered.state == InclinationState::Dynamic) {
    if (rate > margin * settings_.maxRateDps || filtered.state == InclinationState::Dynamic)
      reject(BaselineState::Motion);
    return;
  }
  if (!filtered.valid() || !isfinite(filtered.absolute.roll) || !isfinite(filtered.absolute.pitch) ||
      !isfinite(filtered.absolute.tilt) || !imu::tilt::hasDirection(filtered.gravity)) {
    reject(BaselineState::InvalidSample);
    return;
  }
  if (!nearby(direction, filtered.gravity, settings_.maxRawDeviationG)) {
    if (!nearby(direction, filtered.gravity, margin * settings_.maxRawDeviationG)) reject(BaselineState::Motion);
    return;
  }

  if (!collecting) {
    if (stability_.count && !nearby(direction, stableAnchor_, settings_.maxDirectionChord)) {
      if (nearby(direction, stableAnchor_, margin * settings_.maxDirectionChord)) return;
      if (state_ == BaselineState::WaitingStability) { reject(BaselineState::Motion); return; }
      resetStability();
    }
    if (!stability_.count) stableAnchor_ = direction;
    if (!ready_) {
      stability_.add(accel, gyro);
      if (stability_.count == settings_.stableSamples) {
        if (!stability_.quiet(settings_)) { resetStability(); return; }
        ready_ = true;
      }
    }
  }
  lastEligibleUs_ = sample.timeUs;
  if (state_ == BaselineState::WaitingStability) {
    state_ = BaselineState::Collecting;
    captureAnchor_ = stableAnchor_ = direction;
    firstCollectedUs_ = sample.timeUs;
  }
  if (state_ != BaselineState::Collecting) return;
  if (!nearby(direction, captureAnchor_, settings_.maxDirectionChord)) { reject(BaselineState::Motion); return; }

  capture_.add(accel, gyro);
  gravitySum_.x += filtered.gravity.x;
  gravitySum_.y += filtered.gravity.y;
  gravitySum_.z += filtered.gravity.z;
  if (capture_.count % settings_.stableSamples == 0 && !capture_.quiet(settings_)) {
    reject(BaselineState::Motion);
    return;
  }
  if (capture_.count >= target_ &&
      sample.timeUs - firstCollectedUs_ >= int64_t(settings_.durationUs) - config::kSampleIntervalUs)
    state_ = BaselineState::Validating;
}

bool BaselineCapture::takeWrite(uint32_t frame, BaselineRecord& record) {
  if (state_ != BaselineState::Validating) return false;
  Inclination reference;
  reference.gravity = imu::tilt::normalized(gravitySum_);
  reference.absolute = imu::tilt::fromGravity(reference.gravity);
  if (!capture_.quiet(settings_)) {
    reject(BaselineState::Motion);
    return false;
  }
  const imu::Angles angles{reference.absolute.roll, legacyPitch(reference), reference.absolute.tilt};
  if (!isfinite(angles.roll) || !isfinite(angles.pitch) || !isfinite(angles.tilt)) {
    reject(BaselineState::InvalidSample);
    return false;
  }
  pending_ = {angles, capture_.count, frame};
  record = pending_;
  state_ = BaselineState::Saving;
  return true;
}

void BaselineCapture::finishWrite(bool written) {
  if (state_ != BaselineState::Saving) return;
  if (!written) { reject(BaselineState::StorageError); return; }
  saved_ = pending_;
  state_ = BaselineState::Complete;
}

BaselineView BaselineCapture::view(uint32_t frame) const {
  return {saved_, state_, capture_.count, target_, ready_, saved_.samples && saved_.frame == frame};
}
} // namespace nodeimu
