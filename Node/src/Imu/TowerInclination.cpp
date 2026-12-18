#include "TowerInclination.h"

namespace nodeimu {
namespace {
using imu::Vec3;
namespace tilt = imu::tilt;
constexpr float kDegreesPerRadian = 57.29577951308232f;

Vec3 subtract(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

Vec3 horizontal(Vec3 direction, Vec3 down) {
  const float projection = direction.x * down.x + direction.y * down.y + direction.z * down.z;
  return tilt::normalized({direction.x - projection * down.x, direction.y - projection * down.y,
                          direction.z - projection * down.z});
}
} // namespace

Inclination TowerInclination::update(const imu::Sample& sample, const imu::CalibrationData& calibration) {
  // The Node publishes the measured pose. Structural references live in Google Apps Script.
  const auto frame = pipeline_.update(sample, calibration, kProductionStage);
  Inclination out;
  out.state = frame.states[kProductionStage];
  out.valid = frame.usable(kProductionStage);
  if (out.valid) {
    out.gravity = frame.gravity[kProductionStage];
    out.absolute = frame.stages[kProductionStage];
  }
  const Vec3 gyro = mounting_.apply(subtract(sample.gyroDps, calibration.gyroBiasDps));
  const bool gyroValid = sample.status == imu::SampleStatus::Valid && calibration.gyroConfirmed && imu::finite(gyro);
  out.yawDegrees = updateYaw(sample, gyro, gyroValid, frame.gravity[imu::Complementary], frame.gap);
  return out;
}

void TowerInclination::interrupt() {
  pipeline_.reset();
  gyroContinuous_ = false;
  heading_ = {};
  lastGyroUs_ = -1;
}

float TowerInclination::updateYaw(const imu::Sample& sample, Vec3 gyro, bool gyroValid,
                                  Vec3 gravity, bool gap) {
  if (!gyroValid || !tilt::hasDirection(gravity) || sample.timeUs <= lastGyroUs_) {
    gyroContinuous_ = false;
    return NAN;
  }
  const int64_t elapsed = sample.timeUs - lastGyroUs_;
  if (lastGyroUs_ < 0 || elapsed > config::kMaxFusionGapUs) heading_ = {};
  const float dt = gyroContinuous_ && !gap && elapsed <= config::kMaxFusionGapUs ? elapsed * 1e-6f : 0;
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

float legacyPitch(const Inclination& estimate) {
  const float pitch = -estimate.absolute.pitch;
  if (estimate.gravity.z >= 0 || !isfinite(pitch)) return pitch;
  return pitch > 0 ? 180 - pitch : -180 - pitch;
}
} // namespace nodeimu
