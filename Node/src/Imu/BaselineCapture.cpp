#include "BaselineCapture.h"

namespace nodeimu {
namespace {
using imu::Vec3;
constexpr int64_t kMaxSampleAgeUs = 100000;
constexpr int64_t kMaxCaptureGapUs = 50000;
constexpr int64_t kMaxStabilityGapUs = 160000;
constexpr uint32_t kStabilityTimeoutUs = 10000000;
constexpr float kStabilityMotionMargin = 2.0f;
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
  capture_ = segment_ = {};
  firstSegmentDirection_ = {};
  temperatureC_ = minTemperatureC_ = maxTemperatureC_ = NAN;
  if (!available) {
    state_ = BaselineState::SensorUnavailable;
    return false;
  }
  resetStability();
  lastSeenUs_ = -1;
  state_ = BaselineState::WaitingStability;
  const auto waitUs = settings_.timeoutUs < kStabilityTimeoutUs ? settings_.timeoutUs : kStabilityTimeoutUs;
  deadline_ = now + waitUs;
  gravitySum_ = {};
  return true;
}

void BaselineCapture::resetStability() {
  stability_ = {};
  lastEligibleUs_ = -1;
}

void BaselineCapture::reject(BaselineState reason) {
  resetStability();
  if (active()) {
    capture_ = {};
    state_ = reason;
  }
}

void BaselineCapture::cancel() {
  if (state_ != BaselineState::Saving) reject(BaselineState::Cancelled);
}

void BaselineCapture::restart() {
  resetStability();
  capture_ = {};
  state_ = BaselineState::Idle;
}

void BaselineCapture::observe(const imu::Sample& sample, const Inclination& filtered,
                              const imu::CalibrationData& cal, bool enabled, bool connected,
                              bool calibrating, int64_t now) {
  if (!active() || state_ == BaselineState::Saving) return;
  if (!enabled) { cancel(); return; }
  if (now >= deadline_) { reject(BaselineState::Timeout); return; }
  if (!connected || !cal.gyroConfirmed || calibrating) { reject(BaselineState::SensorUnavailable); return; }
  const bool checking = state_ == BaselineState::WaitingStability;
  const auto rejectSample = [&](BaselineState reason) {
    if (checking) resetStability();
    else reject(reason);
  };
  if (now < sample.timeUs || now - sample.timeUs > kMaxSampleAgeUs) {
    rejectSample(BaselineState::InvalidSample);
    return;
  }

  const int64_t maxGapUs = checking ? kMaxStabilityGapUs : kMaxCaptureGapUs;
  if (lastEligibleUs_ >= 0 && now - lastEligibleUs_ > maxGapUs) {
    rejectSample(BaselineState::InvalidSample);
    if (!checking) return;
  }
  if (lastSeenUs_ >= 0 && (sample.timeUs <= lastSeenUs_ || sample.sequence == lastSequence_)) return;
  const bool skipped = lastSeenUs_ >= 0 && sample.sequence != lastSequence_ + 1;
  lastSeenUs_ = sample.timeUs;
  lastSequence_ = sample.sequence;
  if (skipped || sample.status != imu::SampleStatus::Valid || !isfinite(sample.temperatureC)) {
    rejectSample(BaselineState::InvalidSample);
    return;
  }
  const Vec3 accel = kMounting.apply(cal.accel.apply(sample.accelerationG));
  const auto gyro = subtract(sample.gyroDps, cal.gyroBiasDps);
  const auto direction = imu::tilt::normalized(accel);
  if (!imu::finite(gyro) || !imu::tilt::hasDirection(direction)) {
    rejectSample(BaselineState::InvalidSample);
    return;
  }
  // The pre-check can skip marginal observations. Capture requires valid, contiguous samples.
  const float margin = checking ? kStabilityMotionMargin : 1.0f;
  const float rate = imu::magnitude(gyro);
  if (rate > settings_.maxRateDps || filtered.state == InclinationState::Dynamic) {
    if (rate > margin * settings_.maxRateDps || filtered.state == InclinationState::Dynamic)
      rejectSample(BaselineState::Motion);
    return;
  }
  if (!filtered.valid() || !isfinite(filtered.absolute.roll) || !isfinite(filtered.absolute.pitch) ||
      !isfinite(filtered.absolute.tilt) || !imu::tilt::hasDirection(filtered.gravity)) {
    rejectSample(BaselineState::InvalidSample);
    return;
  }
  if (!nearby(direction, filtered.gravity, settings_.maxRawDeviationG)) {
    if (!nearby(direction, filtered.gravity, margin * settings_.maxRawDeviationG)) rejectSample(BaselineState::Motion);
    return;
  }

  if (checking) {
    if (stability_.count && !nearby(direction, stableAnchor_, settings_.maxDirectionChord)) {
      if (nearby(direction, stableAnchor_, margin * settings_.maxDirectionChord)) return;
      resetStability();
    }
    if (!stability_.count) stableAnchor_ = direction;
    lastEligibleUs_ = sample.timeUs;
    stability_.add(accel, gyro);
    if (stability_.count < settings_.stableSamples) return;
    if (!stability_.quiet(settings_)) { resetStability(); return; }

    state_ = BaselineState::Collecting;
    captureAnchor_ = direction;
    firstCollectedUs_ = sample.timeUs;
    deadline_ = now + settings_.timeoutUs;
  }
  if (state_ != BaselineState::Collecting) return;
  if (!nearby(direction, captureAnchor_, settings_.maxDirectionChord)) { reject(BaselineState::Motion); return; }
  lastEligibleUs_ = sample.timeUs;

  capture_.add(accel, gyro);
  segment_.add(accel, gyro);
  if (capture_.count == 1) {
    temperatureC_ = minTemperatureC_ = maxTemperatureC_ = sample.temperatureC;
  } else {
    temperatureC_ += (sample.temperatureC - temperatureC_) / capture_.count;
    minTemperatureC_ = fminf(minTemperatureC_, sample.temperatureC);
    maxTemperatureC_ = fmaxf(maxTemperatureC_, sample.temperatureC);
  }
  gravitySum_.x += filtered.gravity.x;
  gravitySum_.y += filtered.gravity.y;
  gravitySum_.z += filtered.gravity.z;
  if (segment_.count >= settings_.stableSamples && !acceptSegment()) {
    reject(BaselineState::Motion);
    return;
  }
  if (capture_.count == target_) {
    if (sample.timeUs - firstCollectedUs_ < int64_t(settings_.durationUs) - 2 * config::kSampleIntervalUs)
      reject(BaselineState::InvalidSample);
    else
      state_ = BaselineState::Validating;
  }
}

bool BaselineCapture::acceptSegment() {
  if (!segment_.quiet(settings_) || !capture_.quiet(settings_)) return false;
  const auto direction = imu::tilt::normalized(segment_.accelMean);
  if (!imu::tilt::hasDirection(direction)) return false;
  // Comparing short raw means catches slow motion and late vibration hidden by a quiet full window.
  if (!imu::tilt::hasDirection(firstSegmentDirection_)) firstSegmentDirection_ = direction;
  const bool stable = nearby(direction, firstSegmentDirection_, settings_.maxSegmentDriftChord);
  segment_ = {};
  return stable;
}

bool BaselineCapture::takeWrite(uint32_t frame, BaselineRecord& record) {
  if (state_ != BaselineState::Validating) return false;
  Inclination reference;
  reference.gravity = imu::tilt::normalized(gravitySum_);
  reference.absolute = imu::tilt::fromGravity(reference.gravity);
  if (!capture_.quiet(settings_) || (segment_.count && !acceptSegment())) {
    reject(BaselineState::Motion);
    return false;
  }
  const imu::Angles angles{reference.absolute.roll, legacyPitch(reference), reference.absolute.tilt};
  if (!isfinite(angles.roll) || !isfinite(angles.pitch) || !isfinite(angles.tilt)) {
    reject(BaselineState::InvalidSample);
    return false;
  }
  pending_ = {angles, capture_.count, frame, temperatureC_, minTemperatureC_, maxTemperatureC_};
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
  return {saved_, state_, capture_.count, target_, saved_.samples && saved_.frame == frame};
}
} // namespace nodeimu
