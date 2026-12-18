#include "SensorCalibration.h"
#include "../Config.h"

namespace imu {
namespace {

bool bounded(Vec3 v, float limit) {
  return finite(v) && fabsf(v.x) <= limit && fabsf(v.y) <= limit && fabsf(v.z) <= limit;
}

Vec3 subtract(Vec3 a, Vec3 b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }

Vec3 midpoint(Vec3 a, Vec3 b) {
  return {(a.x + b.x) * 0.5f, (a.y + b.y) * 0.5f, (a.z + b.z) * 0.5f};
}

Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vec3 scaled(Vec3 v, float factor) { return {v.x * factor, v.y * factor, v.z * factor}; }

bool scaleValid(float v) {
  return isfinite(v) && v >= 0.8f && v <= 1.2f;
}

} // namespace

bool CrossAxisCorrection::operator==(const CrossAxisCorrection& other) const {
  return xy == other.xy && xz == other.xz && yx == other.yx &&
         yz == other.yz && zx == other.zx && zy == other.zy;
}

bool CrossAxisCorrection::empty() const { return *this == CrossAxisCorrection{}; }

bool AccelCalibration::fromSixFaces(const Vec3 (&faces)[6], AccelCalibration& result) {
  constexpr float kMaxCenterDisagreementG = 0.02f;
  for (const auto face : faces) {
    if (!finite(face)) return false;
  }
  const Vec3 centers[] = {midpoint(faces[0], faces[1]), midpoint(faces[2], faces[3]),
                          midpoint(faces[4], faces[5])};
  const Vec3 offset{(centers[0].x + centers[1].x + centers[2].x) / 3,
                    (centers[0].y + centers[1].y + centers[2].y) / 3,
                    (centers[0].z + centers[1].z + centers[2].z) / 3};
  for (const auto center : centers) {
    if (magnitude(subtract(center, offset)) > kMaxCenterDisagreementG) return false;
  }

  // Opposite faces measure the columns of the gravity-to-sensor response
  // independently of the offset. Invert those columns to correct later readings.
  const Vec3 x = scaled(subtract(faces[0], faces[1]), 0.5f);
  const Vec3 y = scaled(subtract(faces[2], faces[3]), 0.5f);
  const Vec3 z = scaled(subtract(faces[4], faces[5]), 0.5f);
  const Vec3 yz = cross(y, z);
  const float det = x.x * yz.x + x.y * yz.y + x.z * yz.z;
  if (!isfinite(det) || det < 0.5f) return false;

  const float invDet = 1.0f / det;
  const Vec3 rowX = scaled(yz, invDet);
  const Vec3 rowY = scaled(cross(z, x), invDet);
  const Vec3 rowZ = scaled(cross(x, y), invDet);
  const AccelCalibration candidate{offset, {rowX.x, rowY.y, rowZ.z},
      {rowX.y, rowX.z, rowY.x, rowY.z, rowZ.x, rowZ.y}};
  if (!candidate.valid()) return false;
  result = candidate;
  return true;
}

bool AccelCalibration::valid() const {
  constexpr float kMaxCrossAxis = 0.15f;
  return bounded(offsetG, 0.35f) && scaleValid(scale.x) && scaleValid(scale.y) &&
         scaleValid(scale.z) && bounded({crossAxis.xy, crossAxis.xz, crossAxis.yx}, kMaxCrossAxis) &&
         bounded({crossAxis.yz, crossAxis.zx, crossAxis.zy}, kMaxCrossAxis);
}

Vec3 AccelCalibration::apply(Vec3 v) const {
  const auto delta = subtract(v, offsetG);
  const Vec3 diagonal{delta.x * scale.x, delta.y * scale.y, delta.z * scale.z};
  if (crossAxis.empty()) return diagonal;
  return {diagonal.x + crossAxis.xy * delta.y + crossAxis.xz * delta.z,
          diagonal.y + crossAxis.yx * delta.x + crossAxis.yz * delta.z,
          diagonal.z + crossAxis.zx * delta.x + crossAxis.zy * delta.y};
}

bool TemperatureProfile::valid() const {
  if (!isfinite(minC) || !isfinite(referenceC) || !isfinite(maxC) ||
      minC < -40.0f || maxC > 85.0f || minC > referenceC || referenceC > maxC || maxC - minC < 5.0f)
    return false;
  // Reject implausibly large full-range corrections. These are validation limits, not coefficients.
  const float span = maxC - minC;
  return bounded(accelGPerC, 0.10f / span) && bounded(gyroDpsPerC, config::kCalibrationMaxBiasDps / span)
      && (magnitude(accelGPerC) > 0 || magnitude(gyroDpsPerC) > 0);
}

float TemperatureProfile::boundedTemperature(float temperatureC) const {
  return fminf(maxC, fmaxf(minC, temperatureC));
}

Vec3 CalibrationData::acceleration(const Sample& sample) const {
  Vec3 raw = sample.accelerationG;
  // Stop increasing the correction outside the measured range without clamping the measurement.
  if (thermal.maxC > thermal.minC && isfinite(sample.temperatureC)) {
    const float delta = thermal.boundedTemperature(sample.temperatureC) - thermal.referenceC;
    raw = subtract(raw, scaled(thermal.accelGPerC, delta));
  }
  return accel.apply(raw);
}

Vec3 CalibrationData::gyroscope(const Sample& sample) const {
  Vec3 rate = subtract(sample.gyroDps, gyroBiasDps);
  // Calibrate stores the observed bias at its own mean die temperature, not at referenceC.
  if (thermal.maxC > thermal.minC && isfinite(sample.temperatureC) &&
      gyroBiasTemperatureC >= thermal.minC && gyroBiasTemperatureC <= thermal.maxC) {
    const float delta = thermal.boundedTemperature(sample.temperatureC) - gyroBiasTemperatureC;
    rate = subtract(rate, scaled(thermal.gyroDpsPerC, delta));
  }
  return rate;
}

bool SensorCalibration::load(const CalibrationData& calibration) {
  if (calibration.accelConfirmed && !calibration.accel.valid()) return false;
  data_ = calibration;
  if (!data_.thermal.valid()) data_.thermal = {};
  if (!data_.accelConfirmed) data_.accel = {};
  storedGyro_ = calibration.gyroConfirmed && isfinite(calibration.gyroBiasTemperatureC) &&
                bounded(calibration.gyroBiasDps, config::kCalibrationMaxBiasDps);
  if (!storedGyro_) {
    data_.gyroBiasDps = {};
    data_.gyroBiasTemperatureC = NAN;
  }
  // Stored bias is provisional until confirmed by a new stationary measurement.
  data_.gyroConfirmed = false;
  return true;
}

bool SensorCalibration::setAccelerometer(const AccelCalibration& calibration) {
  if (!calibration.valid()) return false;
  data_.accel = calibration;
  data_.accelConfirmed = true;
  return true;
}

CalibrationData SensorCalibration::forStorage() const {
  CalibrationData result = data_;
  if (storedGyro_) result.gyroConfirmed = true;
  return result;
}

void SensorCalibration::interrupt() {
  diagnostics_.rejected += count_;
  count_ = missedInWindow_ = 0;
  lastSampleUs_ = 0;
  if (active()) state_ = CalibrationState::Checking;
  temperature_ = {};
  for (unsigned i = 0; i < 3; ++i) {
    accel_[i] = gyro_[i] = segmentAccel_[i] = segmentGyro_[i] = {};
  }
}

void SensorCalibration::start(int64_t nowUs) {
  interrupt();
  diagnostics_ = {};
  state_ = CalibrationState::WaitingSensor;
  startedUs_ = nowUs;
  lastFrameUs_ = 0;
  sensorSeen_ = false;
  levelling_ = false;
}

bool SensorCalibration::startLevel(int64_t nowUs, Vec3 gravity) {
  if (!finite(gravity) || fabsf(magnitude(gravity) - 1.0f) > 0.001f) return false;
  start(nowUs);
  levelGravity_ = gravity;
  levelling_ = true;
  return true;
}

void SensorCalibration::cancel() {
  if (active()) {
    interrupt();
    state_ = CalibrationState::Cancelled;
  }
}

void SensorCalibration::note(CalibrationIssue issue, uint32_t count) {
  diagnostics_.last = issue;
  diagnostics_.events[static_cast<unsigned>(issue)] += count;
}

bool SensorCalibration::stabilityValidated() const {
  return count_ >= config::kCalibrationMotionWindow && state_ != CalibrationState::Timeout;
}

bool SensorCalibration::reject(CalibrationIssue issue, CalibrationState state, bool restart) {
  note(issue);
  ++diagnostics_.rejected;
  if (restart) interrupt();
  state_ = state;
  return false;
}

bool SensorCalibration::update(const Sample& sample, uint32_t skipped) {
  if (!active() || sample.timeUs < startedUs_) return false;
  diagnostics_.elapsedUs = sample.timeUs - startedUs_;
  if (diagnostics_.elapsedUs >= config::kCalibrationTimeoutUs) {
    ++diagnostics_.events[static_cast<unsigned>(CalibrationIssue::Timeout)];
    if (diagnostics_.last == CalibrationIssue::None) diagnostics_.last = CalibrationIssue::Timeout;
    state_ = CalibrationState::Timeout;
    return false;
  }
  const bool operational = sample.status == SampleStatus::Valid && finite(sample.gyroDps) &&
                           finite(sample.accelerationG) && isfinite(sample.temperatureC);
  sensorSeen_ = sensorSeen_ || operational;
  if (lastFrameUs_ && (sample.timeUs <= lastFrameUs_ || sample.sequence == lastSequence_)) {
    return reject(CalibrationIssue::Gap, CalibrationState::SampleRejected, false);
  }
  if (lastFrameUs_ && !skipped &&
      (sample.sequence - lastSequence_ != 1 ||
       sample.timeUs - lastFrameUs_ > config::kSampleIntervalUs * 3 / 2)) skipped = 1;
  lastFrameUs_ = sample.timeUs;
  lastSequence_ = sample.sequence;
  if (skipped) {
    note(CalibrationIssue::Gap, skipped);
    diagnostics_.rejected += skipped;
    missedInWindow_ += skipped;
  }
  if (count_ && sample.timeUs - lastSampleUs_ > config::kCalibrationMaxGapUs) {
    note(CalibrationIssue::Gap);
    interrupt();
  }
  if (sample.status == SampleStatus::Offline || sample.status == SampleStatus::Starting) {
    interrupt();
    state_ = CalibrationState::WaitingSensor;
    if (sample.status == SampleStatus::Offline)
      return reject(CalibrationIssue::Offline, CalibrationState::WaitingSensor, false);
    return false;
  }
  if (sample.status == SampleStatus::NotReady || sample.status == SampleStatus::I2cError) {
    return reject(sample.status == SampleStatus::I2cError ? CalibrationIssue::I2c : CalibrationIssue::Gap,
                  sensorSeen_ ? CalibrationState::SampleRejected : CalibrationState::WaitingSensor,
                  ++missedInWindow_ > config::kCalibrationMaxMissesPerWindow);
  }
  if (missedInWindow_ > config::kCalibrationMaxMissesPerWindow) interrupt();
  if (!operational)
    return reject(CalibrationIssue::SensorData, CalibrationState::SampleRejected, true);
  if (!bounded(sample.gyroDps, config::kCalibrationMaxBiasDps))
    return reject(CalibrationIssue::BiasRange, CalibrationState::SampleRejected, true);

  const Vec3 a = data_.acceleration(sample);
  const Vec3 g = sample.gyroDps;
  const float norm = magnitude(a);
  if (!finite(a) || fabsf(norm - 1) > config::kCalibrationGravityToleranceG)
    return reject(CalibrationIssue::Gravity, CalibrationState::SampleRejected, true);
  const Vec3 direction{a.x / norm, a.y / norm, a.z / norm};
  if (levelling_) {
    const Vec3 error{direction.x - levelGravity_.x, direction.y - levelGravity_.y,
                     direction.z - levelGravity_.z};
    if (magnitude(error) > config::kLevelReferenceChord)
      return reject(CalibrationIssue::LevelReference, CalibrationState::SampleRejected, true);
  }
  if (!count_) {
    gravityAnchor_ = direction;
    gyroAnchor_ = g;
  } else {
    const Vec3 rateChange{g.x - gyroAnchor_.x, g.y - gyroAnchor_.y, g.z - gyroAnchor_.z};
    const Vec3 gravityChange{direction.x - gravityAnchor_.x, direction.y - gravityAnchor_.y,
                             direction.z - gravityAnchor_.z};
    if (!bounded(rateChange, config::kCalibrationGyroChangeDps) ||
        magnitude(gravityChange) > config::kCalibrationGravityChange)
      return reject(CalibrationIssue::Motion, CalibrationState::MotionDetected, true);
  }
  state_ = stabilityValidated() ? CalibrationState::Collecting : CalibrationState::Checking;
  lastSampleUs_ = sample.timeUs;
  temperature_.add(sample.temperatureC);

  const float aValues[] = {a.x, a.y, a.z};
  const float gValues[] = {g.x, g.y, g.z};
  for (unsigned i = 0; i < 3; ++i) {
    accel_[i].add(aValues[i]);
    gyro_[i].add(gValues[i]);
    segmentAccel_[i].add(aValues[i]);
    segmentGyro_[i].add(gValues[i]);
  }
  ++count_;
  if (count_ % config::kCalibrationMotionWindow == 0 || count_ == config::kCalibrationSamples) {
    bool accelNoisy = false, gyroNoisy = false;
    for (unsigned i = 0; i < 3; ++i) {
      accelNoisy |= accel_[i].standardDeviation() > config::kCalibrationAccelSdG ||
                    segmentAccel_[i].standardDeviation() > config::kCalibrationAccelSdG;
      gyroNoisy |= gyro_[i].standardDeviation() > config::kCalibrationGyroSdDps ||
                   segmentGyro_[i].standardDeviation() > config::kCalibrationGyroSdDps;
      segmentAccel_[i] = segmentGyro_[i] = {};
    }
    if (accelNoisy || gyroNoisy) {
      if (accelNoisy) note(CalibrationIssue::AccelNoise);
      if (gyroNoisy) note(CalibrationIssue::GyroNoise);
      interrupt();
      state_ = CalibrationState::SampleRejected;
      return false;
    }
    missedInWindow_ = 0;
    state_ = CalibrationState::Collecting;
  }
  if (count_ < config::kCalibrationSamples) return false;

  if (levelling_) {
    auto accel = data_.accel;
    accel.offsetG.x += (accel_[0].mean() - levelGravity_.x) / accel.scale.x;
    accel.offsetG.y += (accel_[1].mean() - levelGravity_.y) / accel.scale.y;
    accel.offsetG.z += (accel_[2].mean() - levelGravity_.z) / accel.scale.z;
    if (!setAccelerometer(accel)) {
      note(CalibrationIssue::LevelReference);
      interrupt();
      state_ = CalibrationState::SampleRejected;
      return false;
    }
  }
  data_.gyroBiasDps = {static_cast<float>(gyro_[0].mean()), static_cast<float>(gyro_[1].mean()),
                      static_cast<float>(gyro_[2].mean())};
  data_.gyroConfirmed = true;
  data_.gyroBiasTemperatureC = static_cast<float>(temperature_.mean());
  state_ = CalibrationState::Complete;
  return true;
}

} // namespace imu
