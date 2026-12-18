#include "InclinationPipeline.h"

namespace imu {
namespace {
void publishOrientation(InclinationFrame& frame, Stage stage, Vec3 gravity, StageState unavailable) {
  const auto angles = tilt::fromGravity(gravity);
  if (!isfinite(angles.tilt)) {
    frame.states[stage] = unavailable;
    return;
  }
  frame.gravity[stage] = gravity;
  frame.stages[stage] = angles;
  frame.states[stage] = isfinite(angles.roll) ? StageState::Ready : StageState::Partial;
}
Vec3 subtract(Vec3 a, Vec3 b) {
  return {a.x - b.x, a.y - b.y, a.z - b.z};
}
float periods(int64_t previous, int64_t now) {
  return previous >= 0 ? (now - previous) / static_cast<float>(config::kSampleIntervalUs) : 1.0f;
}
bool differs(config::KalmanParameters a, config::KalmanParameters b) {
  return a.q != b.q || a.r != b.r;
}
} // namespace

InclinationPipeline::InclinationPipeline(const FilterSettings& s) { configure(s); }

bool InclinationPipeline::configure(const FilterSettings& s) {
  if (!isfinite(s.alpha) || s.alpha < 0 || s.alpha >= 1 || !s.standalone.valid() || !s.hybrid.valid() ||
      !isfinite(s.thresholdDeg) || s.thresholdDeg <= 0 ||
      !s.window || s.window > config::kMovingAverageSize || !s.mounting.valid()) return false;

  StageMask affected = 0;
  if (s.window != settings_.window) {
    accelWindow_ = Window(s.window);
    finalWindow_ = Window(s.window);
    affected |= stageBit(MovingAverage) | stageBit(Final);
  }
  if (differs(s.standalone, settings_.standalone)) {
    standalone_.configure(s.standalone);
    lastGravityUs_ = -1;
    affected |= stageBit(StandaloneKalman);
  }
  if (differs(s.hybrid, settings_.hybrid)) {
    hybrid_.configure(s.hybrid);
    finalWindow_.reset();
    affected |= stageBit(Hybrid) | stageBit(Final);
  }
  if (s.alpha != settings_.alpha) {
    complementary_.configure(s.alpha);
    resetFusion();
    affected |= kAllStages & ~kAccelStages;
  }
  if (s.mounting.x != settings_.mounting.x || s.mounting.y != settings_.mounting.y ||
      s.mounting.z != settings_.mounting.z) {
    reset();
    affected = kAllStages;
  }
  settings_ = s;
  if (affected) clearBaseline(affected);
  return true;
}

Vec3 InclinationPipeline::Window::update(Vec3 direction) {
  const Vec3 mean{x.update(direction.x), y.update(direction.y), z.update(direction.z)};
  if (!z.ready() || magnitude(mean) < config::kMovingAverageMinResultant) return {};
  return tilt::normalized(mean);
}

void InclinationPipeline::resetFusedOrientation() {
  lastFusionGravityUs_ = -1;
  complementary_.reset();
  hybrid_.reset();
  finalWindow_.reset();
}

void InclinationPipeline::resetFusion() {
  resetFusedOrientation();
  stationarySamples_ = 0;
}

void InclinationPipeline::reset() {
  haveSample_ = false;
  lastGravityUs_ = -1;
  standalone_.reset();
  accelWindow_.reset();
  resetFusion();
}

Angles Baseline::relative(Stage stage, Angles current, Vec3 currentGravity) const {
  if (!has(stage)) return {};
  return {tilt::wrap180(current.roll - angles[stage].roll), current.pitch - angles[stage].pitch,
          tilt::separation(gravity[stage], currentGravity)};
}

bool InclinationPipeline::startBaseline(const InclinationFrame& f, int64_t nowUs, Stage source,
                                        bool accelFallback) {
  if (capture_.active() || !f.usable(source) || (accelFallback && !accelerometerOnly(source))) return false;
  captureStages_ = 0;
  for (uint8_t i = 0; i < StageCount; ++i) {
    const auto stage = static_cast<Stage>(i);
    if ((!accelFallback || accelerometerOnly(stage)) && f.usable(stage)) captureStages_ |= stageBit(stage);
  }
  captureSource_ = source;
  captureFallback_ = accelFallback;
  captureAnchored_ = false;
  captureDeadlineUs_ = nowUs + int64_t(config::kBaselineCaptureTimeoutMs) * 1000;
  restartBaselineWindow();
  return true;
}

bool InclinationPipeline::cancelBaseline() {
  if (!capture_.active()) return false;
  capture_.state = BaselineState::Cancelled;
  return true;
}

void InclinationPipeline::clearBaseline(StageMask affected) {
  const bool cancelled = cancelBaseline();
  baseline_.valid &= ~affected;
  if (!baseline_.valid) {
    baseline_ = {};
    if (!cancelled) capture_ = {};
  }
}

void InclinationPipeline::restartBaselineWindow() {
  for (auto& sum : captureSum_) sum = {};
  captureEvidenceUs_ = 0;
  capture_ = {BaselineState::WaitingStable, 0};
}

bool InclinationPipeline::finishBaseline(int64_t nowUs) {
  Baseline next;
  next.source = captureSource_;
  next.accelFallback = captureFallback_;
  next.capturedUs = nowUs;
  const double inverse = 1.0 / capture_.accepted;
  for (uint8_t i = 0; i < StageCount; ++i) {
    const auto stage = static_cast<Stage>(i);
    if (!(captureStages_ & stageBit(stage))) continue;
    const auto& sum = captureSum_[i];
    const Vec3 vector{float(sum.gx * inverse), float(sum.gy * inverse), float(sum.gz * inverse)};
    const float norm = magnitude(vector);
    if (!isfinite(norm) || norm < 0.95f) return false;
    next.gravity[i] = {vector.x / norm, vector.y / norm, vector.z / norm};
    next.angles[i] = tilt::fromGravity(next.gravity[i]);
    next.valid |= stageBit(stage);
  }
  baseline_ = next;
  return true;
}

void InclinationPipeline::updateBaseline(const InclinationFrame& frame,
                                         const BaselineObservation& obs, int64_t nowUs) {
  if (!capture_.active()) return;
  if (nowUs >= captureDeadlineUs_) {
    capture_.state = BaselineState::Timeout;
    return;
  }
  if (capture_.accepted && (frame.dynamic || obs.saturated ||
                           nowUs - captureEvidenceUs_ > config::kBaselineMaxUnobservedUs))
    restartBaselineWindow();
  if (!obs.usable) return;

  // Keep the original capture direction even after discarding a window affected by motion.
  const bool moving = obs.gyroConfirmed ? magnitude(obs.gyro) > config::kBaselineRateDps :
                      captureAnchored_ && magnitude(subtract(obs.gyro, captureGyro_)) > config::kBaselineRateDps;
  if (moving || (captureAnchored_ &&
                 magnitude(subtract(obs.gravity, captureGravity_)) > config::kBaselineGravityChange)) {
    if (capture_.accepted) restartBaselineWindow();
    return;
  }
  captureEvidenceUs_ = nowUs;
  if (!frame.stable) return;

  for (uint8_t i = 0; i < StageCount; ++i)
    if ((captureStages_ & stageBit(static_cast<Stage>(i))) && !frame.usable(static_cast<Stage>(i))) return;

  if (!captureAnchored_) {
    captureAnchored_ = true;
    captureGravity_ = obs.gravity;
    captureGyro_ = obs.gyro;
  }
  for (uint8_t i = 0; i < StageCount; ++i) {
    if (!(captureStages_ & stageBit(static_cast<Stage>(i)))) continue;
    auto& sum = captureSum_[i];
    const auto gravity = frame.gravity[i];
    sum.gx += gravity.x;
    sum.gy += gravity.y;
    sum.gz += gravity.z;
  }
  capture_.state = BaselineState::Collecting;
  if (++capture_.accepted == config::kBaselineCaptureSamples) {
    if (finishBaseline(nowUs)) capture_.state = BaselineState::Complete;
    else restartBaselineWindow();
  }
}

void InclinationPipeline::evaluateStationary(Vec3 direction, Vec3 gyro, bool confirmed, bool valid) {
  if (!valid || (confirmed && magnitude(gyro) > config::kBaselineRateDps)) {
    stationarySamples_ = 0;
    return;
  }
  if (!stationarySamples_ ||
      magnitude(subtract(direction, stationaryGravity_)) > config::kBaselineGravityChange ||
      (!confirmed && magnitude(subtract(gyro, stationaryGyro_)) > config::kBaselineRateDps)) {
    stationaryGravity_ = direction;
    stationaryGyro_ = gyro;
    stationarySamples_ = 1;
  } else if (stationarySamples_ < config::kBaselineStableSamples) {
    ++stationarySamples_;
  }
}

InclinationFrame InclinationPipeline::measure(const Sample& s, const CalibrationData& c,
                                              BaselineObservation& observation) {
  InclinationFrame out;
  observation.saturated = s.status == SampleStatus::Saturated || s.status == SampleStatus::GyroSaturated;
  if (!hasAcceleration(s.status)) {
    if (s.status == SampleStatus::Saturated)
      for (auto& state : out.states) state = StageState::InvalidAcceleration;
    if (haveSample_) {
      accelWindow_.reset();
      finalWindow_.reset();
      stationarySamples_ = 0;
    }
    return out;
  }

  const int64_t elapsed = haveSample_ ? s.timeUs - lastUs_ : config::kSampleIntervalUs;
  if (haveSample_ && (elapsed <= 0 || s.sequence == lastSequence_)) {
    out.gap = true;
    for (auto& state : out.states) state = StageState::Gap;
    return out;
  }
  if (haveSample_ && (s.sequence - lastSequence_ != 1 || elapsed > 3 * config::kSampleIntervalUs / 2)) {
    out.gap = true;
    accelWindow_.reset();
    finalWindow_.reset();
    stationarySamples_ = 0;
  }
  if (elapsed > config::kMaxFusionGapUs) reset();
  lastUs_ = s.timeUs;
  lastSequence_ = s.sequence;
  haveSample_ = true;

  const Vec3 a = settings_.mounting.apply(c.accel.apply(s.accelerationG));
  const float norm = magnitude(a);
  const float invNorm = isfinite(norm) && norm >= 1e-6f ? 1.0f / norm : 0;
  const Vec3 calibrated = invNorm > 0 ? Vec3{a.x * invNorm, a.y * invNorm, a.z * invNorm} : Vec3{};
  publishOrientation(out, Raw, tilt::normalized(settings_.mounting.apply(s.accelerationG)),
                     StageState::InvalidAcceleration);
  publishOrientation(out, Calibrated, calibrated, StageState::InvalidAcceleration);
  out.dynamic = !isfinite(norm) || fabsf(norm - 1.0f) > config::kGravityToleranceG;
  const bool trustworthy = !out.dynamic;
  if (trustworthy) {
    if (lastGravityUs_ >= 0 && s.timeUs - lastGravityUs_ > config::kMaxFusionGapUs) standalone_.reset();
    publishOrientation(out, StandaloneKalman, standalone_.update(calibrated, periods(lastGravityUs_, s.timeUs)),
                       StageState::WarmingUp);
    publishOrientation(out, MovingAverage, accelWindow_.update(calibrated), StageState::WarmingUp);
    lastGravityUs_ = s.timeUs;
  } else {
    out.states[StandaloneKalman] = out.states[MovingAverage] = StageState::Dynamic;
    accelWindow_.reset();
  }

  const Vec3 gyro = settings_.mounting.apply(c.gyroConfirmed ? subtract(s.gyroDps, c.gyroBiasDps) : s.gyroDps);
  const bool gyroValid = s.status == SampleStatus::Valid && finite(gyro);
  observation.gravity = calibrated;
  observation.gyro = gyro;
  observation.usable = trustworthy && gyroValid;
  observation.gyroConfirmed = c.gyroConfirmed;
  evaluateStationary(observation.gravity, gyro, c.gyroConfirmed, observation.usable);
  out.stable = stationarySamples_ >= config::kBaselineStableSamples;

  const auto fusionState = !c.gyroConfirmed ? StageState::WaitingForGyro
                         : !gyroValid ? StageState::InvalidGyro
                         : trustworthy ? StageState::WarmingUp : StageState::Dynamic;
  out.states[Complementary] = out.states[Hybrid] = out.states[Final] = fusionState;
  if (c.gyroConfirmed && gyroValid) {
    if (lastFusionGravityUs_ >= 0 && s.timeUs - lastFusionGravityUs_ > config::kMaxFusionGapUs)
      resetFusedOrientation();
    // A missing sample provides no integral of its angular velocity.
    const float dt = out.gap ? 0.0f : elapsed * 1e-6f;
    const Vec3 fused = complementary_.update(trustworthy ? calibrated : Vec3{}, gyro, dt);
    publishOrientation(out, Complementary, fused, fusionState);
    if (trustworthy && stageHasOrientation(out.states[Complementary])) {
      const Vec3 hybrid = hybrid_.update(fused, periods(lastFusionGravityUs_, s.timeUs));
      publishOrientation(out, Hybrid, hybrid, StageState::WarmingUp);
      if (stageHasOrientation(out.states[Hybrid]))
        publishOrientation(out, Final, finalWindow_.update(hybrid), StageState::WarmingUp);
      else finalWindow_.reset();
      out.ready = stageHasOrientation(out.states[Final]);
      lastFusionGravityUs_ = s.timeUs;
    } else if (!trustworthy) {
      out.gyroPrediction = stageHasOrientation(out.states[Complementary]);
      if (out.gyroPrediction) out.states[Complementary] = StageState::Prediction;
      finalWindow_.reset();
    } else {
      resetFusedOrientation();
    }
  } else {
    resetFusedOrientation();
  }

  return out;
}

InclinationFrame InclinationPipeline::update(const Sample& s, const CalibrationData& c, Stage selected) {
  BaselineObservation observation;
  auto out = measure(s, c, observation);
  updateBaseline(out, observation, s.timeUs);
  out.baselineCapture = capture_;
  out.baselineStages = baseline_.valid;
  out.baselineSet = baseline_.valid != 0;
  out.baselineSource = baseline_.source;
  out.baselineFallback = out.baselineSet && baseline_.accelFallback;
  if (baseline_.has(selected) && stageHasOrientation(out.states[selected]) && !out.dynamic)
    out.relative = baseline_.relative(selected, out.stages[selected], out.gravity[selected]);
  if (baseline_.has(Final) && out.ready) {
    const auto relative = selected == Final ? out.relative :
        baseline_.relative(Final, out.stages[Final], out.gravity[Final]);
    const float threshold = settings_.thresholdDeg;
    out.alertReady = isfinite(threshold) && threshold > 0;
    if (out.alertReady) {
      if (fabsf(relative.roll) >= threshold) out.alertAxes |= 1;
      if (fabsf(relative.pitch) >= threshold) out.alertAxes |= 2;
      if (relative.tilt >= threshold) out.alertAxes |= 4;
    }
  }
  return out;
}

} // namespace imu
