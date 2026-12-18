#pragma once
#include "../Config.h"
#include "../SensorCalibration/SensorCalibration.h"
#include "../ComplementaryFilter/ComplementaryFilter.h"
#include "../KalmanFilter/KalmanFilter.h"
#include "../MovingAverageFilter/MovingAverageFilter.h"
#include "../TiltCalculator/TiltCalculator.h"

namespace imu {

enum Stage : uint8_t { Raw, Calibrated, Complementary, StandaloneKalman, Hybrid, MovingAverage, Final, StageCount };
enum class StageState : uint8_t {
  SensorUnavailable, InvalidAcceleration, WaitingForGyro, InvalidGyro, Dynamic,
  Gap, WarmingUp, Ready, Prediction, Partial
};
inline bool stageHasOrientation(StageState state) {
  return state == StageState::Ready || state == StageState::Partial;
}
inline bool stageHasData(StageState state) {
  return stageHasOrientation(state) || state == StageState::Prediction;
}
inline bool accelerometerOnly(Stage stage) {
  return stage == Raw || stage == Calibrated || stage == StandaloneKalman || stage == MovingAverage;
}
using StageMask = uint8_t;
constexpr StageMask stageBit(Stage stage) {
  return stage < StageCount ? StageMask{1} << stage : 0;
}
constexpr StageMask kAllStages = (1u << StageCount) - 1u;
constexpr StageMask kAccelStages = stageBit(Raw) | stageBit(Calibrated) |
                                   stageBit(StandaloneKalman) | stageBit(MovingAverage);

struct Baseline {
  Angles angles[StageCount];
  Vec3 gravity[StageCount];
  int64_t capturedUs = 0;
  StageMask valid = 0;
  Stage source = Final;
  bool accelFallback = false;

  bool has(Stage stage) const { return (valid & stageBit(stage)) != 0; }
  Angles relative(Stage stage, Angles current, Vec3 currentGravity) const;
};

enum class BaselineState : uint8_t { Idle, WaitingStable, Collecting, Complete, Timeout, Cancelled };
struct BaselineProgress {
  BaselineState state = BaselineState::Idle;
  uint32_t accepted = 0;
  bool active() const { return state == BaselineState::WaitingStable || state == BaselineState::Collecting; }
};

struct FilterSettings {
  float alpha = config::kComplementaryAlpha;
  config::KalmanParameters standalone = config::kStandaloneGravityKalman;
  config::KalmanParameters hybrid = config::kHybridGravityKalman;
  float thresholdDeg = config::kAlertThresholdDeg;
  size_t window = config::kMovingAverageSize;
  tilt::Mounting mounting{config::kMountingX, config::kMountingY, config::kMountingZ};
};
static_assert(tilt::Mounting{config::kMountingX, config::kMountingY, config::kMountingZ}.valid(),
              "Mounting must be a right-handed signed axis permutation");

struct InclinationFrame {
  Angles stages[StageCount];
  Vec3 gravity[StageCount];
  StageState states[StageCount]{};
  Angles relative;
  bool gap = false, dynamic = false, gyroPrediction = false;
  bool ready = false, alertReady = false, baselineSet = false, stable = false;
  Stage baselineSource = Final;
  bool baselineFallback = false;
  StageMask baselineStages = 0;
  BaselineProgress baselineCapture;
  uint8_t alertAxes = 0;

  bool usable(Stage stage) const {
    return stage < StageCount && !gap && !dynamic && stageHasOrientation(states[stage]);
  }
};

class InclinationPipeline {
 public:
  explicit InclinationPipeline(const FilterSettings& settings = {});
  bool configure(const FilterSettings& settings);
  InclinationFrame update(const Sample& sample, const CalibrationData& calibration, Stage selected = Final);
  void reset();
  void resetFusion();
  bool startBaseline(const InclinationFrame& current, int64_t nowUs, Stage source = Final,
                     bool accelFallback = false);
  bool setBaseline(const InclinationFrame& current, Stage source = Final, bool accelFallback = false) {
    return startBaseline(current, lastUs_, source, accelFallback);
  }
  bool cancelBaseline();
  void clearBaseline(StageMask affected = kAllStages);
  const Baseline& baseline() const { return baseline_; }
  BaselineProgress baselineProgress() const { return capture_; }

 private:
  struct Window {
    explicit Window(size_t size) : x(size), y(size), z(size) {}
    void reset() { x.reset(); y.reset(); z.reset(); }
    Vec3 update(Vec3 direction);
    MovingAverageFilter x, y, z;
  };
  struct BaselineObservation {
    Vec3 gravity, gyro;
    bool usable = false, gyroConfirmed = false, saturated = false;
  };
  struct BaselineAccumulator {
    double gx = 0, gy = 0, gz = 0;
  };

  FilterSettings settings_;
  ComplementaryFilter complementary_{settings_.alpha};
  KalmanFilter standalone_{settings_.standalone}, hybrid_{settings_.hybrid};
  Window accelWindow_{settings_.window}, finalWindow_{settings_.window};
  Baseline baseline_;
  BaselineProgress capture_;
  BaselineAccumulator captureSum_[StageCount];
  Vec3 captureGravity_, captureGyro_, stationaryGravity_, stationaryGyro_;
  int64_t captureDeadlineUs_ = 0, captureEvidenceUs_ = 0;
  StageMask captureStages_ = 0;
  int64_t lastUs_ = 0, lastGravityUs_ = -1, lastFusionGravityUs_ = -1;
  uint32_t lastSequence_ = 0;
  unsigned stationarySamples_ = 0;
  Stage captureSource_ = Final;
  bool haveSample_ = false, captureFallback_ = false, captureAnchored_ = false;

  void resetFusedOrientation();
  void evaluateStationary(Vec3 a, Vec3 gyro, bool gyroConfirmed, bool valid);
  InclinationFrame measure(const Sample& sample, const CalibrationData& calibration,
                           BaselineObservation& observation);
  void updateBaseline(const InclinationFrame& frame, const BaselineObservation& observation, int64_t nowUs);
  void restartBaselineWindow();
  bool finishBaseline(int64_t nowUs);
};

} // namespace imu
