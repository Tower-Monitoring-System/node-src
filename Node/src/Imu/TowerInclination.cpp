#include "TowerInclination.h"

namespace nodeimu {
namespace {
using imu::Vec3;
namespace tilt = imu::tilt;
constexpr float kDegreesPerRadian = 57.29577951308232f;
constexpr float kVibrationAccelG = 0.040f;
constexpr float kVibrationGyroDps = 3.0f;
constexpr float kVibrationEnter = 0.90f, kVibrationExit = 0.45f;

static_assert(tilt::Mounting{config::kMountingX, config::kMountingY, config::kMountingZ}.valid(),
              "Mounting must be a right-handed signed axis permutation");

Vec3 subtract(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

Vec3 horizontal(Vec3 direction, Vec3 down) {
  const float projection = direction.x * down.x + direction.y * down.y + direction.z * down.z;
  return tilt::normalized({direction.x - projection * down.x, direction.y - projection * down.y,
                          direction.z - projection * down.z});
}
} // namespace

Inclination TowerInclination::update(const imu::Sample& sample, const imu::CalibrationData& calibration) {
  Inclination out;
  out.alarm = alarm_;
  out.baselineSamples = baselineCount_;
  if (sample.timeUs <= lastUs_ || (lastUs_ >= 0 && sample.sequence == lastSequence_)) {
    breakOutput();
    out.baselineSamples = baselineCount_;
    gyroContinuous_ = false;
    return out;
  }
  const int64_t now = sample.timeUs;
  const bool gap = lastUs_ >= 0 && (sample.sequence - lastSequence_ != 1 ||
                                  now - lastUs_ > config::kSampleIntervalUs * 3 / 2);
  if (lastUs_ >= 0 && now - lastUs_ > config::kMaxFusionGapUs) interrupt();
  if (gap) breakOutput();
  lastUs_ = now;
  lastSequence_ = sample.sequence;

  Vec3 acceleration, observed;
  float norm = NAN;
  if (imu::hasAcceleration(sample.status)) {
    acceleration = mounting_.apply(calibration.accel.apply(sample.accelerationG));
    norm = imu::magnitude(acceleration);
    if (isfinite(norm) && fabsf(norm - 1) <= config::kGravityToleranceG)
      observed = {acceleration.x / norm, acceleration.y / norm, acceleration.z / norm};
  }
  if (lastGravityUs_ >= 0 && now - lastGravityUs_ > config::kMaxFusionGapUs) {
    kalman_.reset();
    complementary_.reset();
    heading_ = {};
    lastGravityUs_ = -1;
  }
  if (tilt::hasDirection(observed)) {
    const float periods = lastGravityUs_ < 0 ? 1 :
        (now - lastGravityUs_) / static_cast<float>(config::kSampleIntervalUs);
    out.standaloneGravity = kalman_.update(observed, periods);
    lastGravityUs_ = now;
  }
  const Vec3 gyro = mounting_.apply(subtract(sample.gyroDps, calibration.gyroBiasDps));
  if (sample.status != imu::SampleStatus::Valid || !calibration.gyroConfirmed || !imu::finite(gyro)) {
    breakOutput();
    out.baselineSamples = baselineCount_;
    gyroContinuous_ = false;
    return out;
  }

  if (lastGyroUs_ >= 0 && now - lastGyroUs_ > config::kMaxFusionGapUs) {
    complementary_.reset();
    heading_ = {};
    gyroContinuous_ = false;
  }
  // When a slot is missing, its angular velocity is unknown.
  const float dt = !gap && gyroContinuous_ ? (now - lastGyroUs_) * 1e-6f : 0;
  lastGyroUs_ = now;
  gyroContinuous_ = true;
  const auto fused = complementary_.update(out.standaloneGravity, gyro, dt);
  const bool hasEstimate = tilt::hasDirection(fused);
  const float yaw = hasEstimate ? updateYaw(fused, gyro, dt) : NAN;
  if (hasEstimate && isfinite(norm)) {
    out.linearAcceleration = subtract(acceleration, fused);
    out.vibrationG = imu::magnitude(out.linearAcceleration);
  } else if (isfinite(norm)) {
    // Without gravity direction, the norm deviation is a lower bound on linear acceleration.
    out.vibrationG = fabsf(norm - 1);
  }
  const float score = vibrationMean_.update(fminf(4,
      fmaxf(out.vibrationG / kVibrationAccelG, imu::magnitude(gyro) / kVibrationGyroDps)));
  if (score >= kVibrationEnter) vibrating_ = true;
  else if (score <= kVibrationExit) vibrating_ = false;
  out.vibrating = vibrating_;
  if (!hasEstimate || !tilt::hasDirection(observed)) {
    breakOutput();
    out.baselineSamples = baselineCount_;
    return out;
  }

  const Vec3 averaged{meanX_.update(fused.x), meanY_.update(fused.y), meanZ_.update(fused.z)};
  if (!meanZ_.ready() || imu::magnitude(averaged) < config::kMovingAverageMinResultant) {
    alarmSinceUs_ = -1;
    out.baselineSamples = baselineCount_;
    return out;
  }
  out.gravity = tilt::normalized(averaged);
  out.absolute = tilt::fromGravity(out.gravity);
  out.valid = isfinite(out.absolute.tilt);
  out.yawDegrees = yaw;
  updateBaseline(out.gravity, observed, gyro);
  out.baselineSamples = baselineCount_;
  if (tilt::hasDirection(baseline_)) {
    out.relative = {tilt::wrap180(out.absolute.roll - baselineAngles_.roll),
                    out.absolute.pitch - baselineAngles_.pitch, tilt::separation(baseline_, out.gravity)};
  }
  updateAlarm(out.absolute.tilt, now);
  out.alarm = alarm_;
  return out;
}

void TowerInclination::breakOutput() {
  meanX_.reset();
  meanY_.reset();
  meanZ_.reset();
  if (!tilt::hasDirection(baseline_)) baselineCount_ = 0;
  alarmSinceUs_ = -1;
}

void TowerInclination::interrupt() {
  breakOutput();
  kalman_.reset();
  complementary_.reset();
  vibrationMean_.reset();
  vibrating_ = gyroContinuous_ = false;
  heading_ = {};
  lastUs_ = lastGravityUs_ = lastGyroUs_ = -1;
}

float TowerInclination::updateYaw(Vec3 gravity, Vec3 gyro, float seconds) {
  // The legacy packet needs heading. A horizontal axis is initialized locally
  // then propagated by gyro, with gravity defining its horizontal plane.
  const Vec3 north = tilt::hasDirection(heading_) ? tilt::rotateGravity(heading_, gyro, seconds)
                                                 : Vec3{1, 0, 0};
  heading_ = horizontal(north, gravity);
  if (!tilt::hasDirection(heading_)) return NAN;
  const float eastX = gravity.y * heading_.z - gravity.z * heading_.y;
  if (hypotf(eastX, heading_.x) <= 1e-4f) return NAN;
  return -atan2f(eastX, heading_.x) * kDegreesPerRadian; // Version 1 yaw sign.
}

void TowerInclination::updateBaseline(Vec3 gravity, Vec3 acceleration, Vec3 gyro) {
  if (tilt::hasDirection(baseline_)) return;
  if (vibrating_ || imu::magnitude(gyro) > config::kBaselineRateDps) {
    baselineCount_ = 0;
    return;
  }
  if (imu::magnitude(subtract(acceleration, gravityAnchor_)) > config::kBaselineGravityChange ||
      imu::magnitude(subtract(gravity, finalAnchor_)) > config::kBaselineGravityChange) baselineCount_ = 0;
  if (!baselineCount_) {
    gravityAnchor_ = acceleration;
    finalAnchor_ = gravity;
    sumX_ = sumY_ = sumZ_ = 0;
  }
  sumX_ += gravity.x;
  sumY_ += gravity.y;
  sumZ_ += gravity.z;
  if (++baselineCount_ == config::kBaselineCaptureSamples) {
    baseline_ = tilt::normalized({float(sumX_), float(sumY_), float(sumZ_)});
    baselineAngles_ = tilt::fromGravity(baseline_);
  }
}

void TowerInclination::updateAlarm(float angle, int64_t now) {
  // Vibration alone is not evidence that an otherwise valid tilt is false.
  const bool threshold = alarm_ ? angle <= kAlarmExitDeg : angle >= kAlarmEnterDeg;
  if (!threshold) alarmSinceUs_ = -1;
  else if (alarmSinceUs_ < 0) alarmSinceUs_ = now;
  else if (now - alarmSinceUs_ >= kAlarmPersistenceUs) {
    alarm_ = !alarm_;
    alarmSinceUs_ = -1;
  }
}

float legacyPitch(const Inclination& estimate) {
  const float pitch = -estimate.absolute.pitch;
  if (estimate.gravity.z >= 0 || !isfinite(pitch)) return pitch;
  return pitch > 0 ? 180 - pitch : -180 - pitch;
}
} // namespace nodeimu
