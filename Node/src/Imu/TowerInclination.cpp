#include "TowerInclination.h"

namespace nodeimu {
namespace {
using imu::Vec3;
namespace tilt = imu::tilt;
constexpr float kDegreesPerRadian = 57.29577951308232f;
constexpr float kVibrationAccelG = 0.040f, kVibrationGyroDps = 3.0f;
constexpr float kVibrationEnter = 0.90f, kVibrationExit = 0.45f;

Vec3 subtract(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

Vec3 horizontal(Vec3 direction, Vec3 down) {
  const float projection = direction.x * down.x + direction.y * down.y + direction.z * down.z;
  return tilt::normalized({direction.x - projection * down.x, direction.y - projection * down.y,
                          direction.z - projection * down.z});
}
} // namespace

Inclination TowerInclination::update(const imu::Sample& sample, const imu::CalibrationData& calibration) {
  frame_ = pipeline_.update(sample, calibration, kProductionStage);
  if (frame_.baselineCapture.state != imu::BaselineState::Idle) progress_ = frame_.baselineCapture;

  Inclination out;
  out.state = frame_.states[kProductionStage];
  out.valid = frame_.usable(kProductionStage);
  const Vec3 gyro = mounting_.apply(subtract(sample.gyroDps, calibration.gyroBiasDps));
  const bool gyroValid = sample.status == imu::SampleStatus::Valid && calibration.gyroConfirmed && imu::finite(gyro);
  out.yawDegrees = updateYaw(sample, gyro, gyroValid);
  out.baselineValid = commissioned_.has(kProductionStage);
  if (out.valid) {
    out.gravity = frame_.gravity[kProductionStage];
    out.absolute = frame_.stages[kProductionStage];
    out.relative = commissioned_.relative(kProductionStage, out.absolute, out.gravity);
  }
  if (imu::hasAcceleration(sample.status)) {
    const auto a = mounting_.apply(calibration.accel.apply(sample.accelerationG));
    if (imu::finite(a)) updateVibration(out, a, gyroValid ? gyro : Vec3{});
  }
  out.vibrating = vibrating_;
  updateAlarm(out.absolute.tilt, sample.timeUs);
  out.alarm = alarm_;
  return out;
}

bool TowerInclination::startBaseline(int64_t nowUs) {
  if (!frame_.ready || !frame_.stable || !pipeline_.startBaseline(frame_, nowUs, kProductionStage)) return false;
  progress_ = pipeline_.baselineProgress();
  return true;
}

bool TowerInclination::takeCompletedBaseline(imu::Baseline& baseline) {
  if (pipeline_.baselineProgress().state != imu::BaselineState::Complete) return false;
  baseline = pipeline_.baseline();
  // Keep capture state separate from the commissioned baseline until NVS confirms the write.
  pipeline_.clearBaseline();
  return true;
}

void TowerInclination::interrupt() {
  pipeline_.clearBaseline();
  pipeline_.reset();
  frame_ = {};
  progress_ = {};
  vibrationMean_.reset();
  vibrating_ = gyroContinuous_ = false;
  heading_ = {};
  lastGyroUs_ = alarmSinceUs_ = -1;
}

float TowerInclination::updateYaw(const imu::Sample& sample, Vec3 gyro, bool gyroValid) {
  const auto gravity = frame_.gravity[imu::Complementary];
  if (!gyroValid || !tilt::hasDirection(gravity) || sample.timeUs <= lastGyroUs_) {
    gyroContinuous_ = false;
    return NAN;
  }
  const int64_t elapsed = sample.timeUs - lastGyroUs_;
  if (lastGyroUs_ < 0 || elapsed > config::kMaxFusionGapUs) heading_ = {};
  const float dt = gyroContinuous_ && !frame_.gap && elapsed <= config::kMaxFusionGapUs ? elapsed * 1e-6f : 0;
  lastGyroUs_ = sample.timeUs;
  gyroContinuous_ = true;

  // LoRa v1 consumes a gyro-relative heading independently of inclination.
  const Vec3 north = tilt::hasDirection(heading_) ? tilt::rotateGravity(heading_, gyro, dt) : Vec3{1, 0, 0};
  heading_ = horizontal(north, gravity);
  if (!tilt::hasDirection(heading_)) return NAN;
  const float eastX = gravity.y * heading_.z - gravity.z * heading_.y;
  if (hypotf(eastX, heading_.x) <= 1e-4f) return NAN;
  return -atan2f(eastX, heading_.x) * kDegreesPerRadian;
}

void TowerInclination::updateVibration(Inclination& out, Vec3 acceleration, Vec3 gyro) {
  const auto fused = frame_.gravity[imu::Complementary];
  const auto direction = tilt::hasDirection(fused) ? fused : out.gravity;
  if (tilt::hasDirection(direction)) {
    out.linearAcceleration = subtract(acceleration, direction);
    out.vibrationG = imu::magnitude(out.linearAcceleration);
  } else {
    // Norm deviation is a lower bound on linear acceleration without a gravity direction.
    out.vibrationG = fabsf(imu::magnitude(acceleration) - 1);
  }
  const float score = vibrationMean_.update(fminf(4,
      fmaxf(out.vibrationG / kVibrationAccelG, imu::magnitude(gyro) / kVibrationGyroDps)));
  if (score >= kVibrationEnter) vibrating_ = true;
  else if (score <= kVibrationExit) vibrating_ = false;
}

void TowerInclination::updateAlarm(float angle, int64_t now) {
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
