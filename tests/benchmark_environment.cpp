// Deterministic host replay of the production inclinometer and baseline record.
#include "BaselineStore.h"
#include "TowerInclination.h"
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <utility>

namespace {
using imu::Sample;
using imu::Vec3;
using Vector = std::array<double, 3>;
constexpr double kPi = 3.14159265358979323846;
constexpr double kDegree = kPi / 180;
constexpr uint32_t kSlotsPerSecond = 1000000 / config::kSampleIntervalUs;
constexpr uint32_t kSlotsPerHour = 3600 * kSlotsPerSecond;
constexpr int64_t kUsPerHour = 3600000000LL;
constexpr int8_t kMounting[] = {config::kMountingX, config::kMountingY, config::kMountingZ};
constexpr std::array<double, 2> kPose{.40, -.25};

struct Profile {
  double accelNoise, gyroNoise, crossAxis, accelSensitivity, gyroSensitivity, vibration, vibrationHz;
  int jitter;
  Vector accelOffset, accelGain, gyroBias, gyroDrift, accelThermal, gyroThermal;
};

Profile readProfile() {
  Profile p{};
  std::cin >> p.accelNoise >> p.gyroNoise >> p.crossAxis >> p.accelSensitivity >> p.gyroSensitivity
           >> p.vibration >> p.vibrationHz >> p.jitter;
  for (Vector* v : {&p.accelOffset, &p.accelGain, &p.gyroBias, &p.gyroDrift, &p.accelThermal, &p.gyroThermal})
    for (auto& x : *v) std::cin >> x;
  if (!std::cin || p.jitter < 0 || 2u * unsigned(p.jitter) >= config::kSampleIntervalUs)
    throw std::runtime_error("Invalid synthetic profile");
  return p;
}

struct Pose {
  double roll = kPose[0], pitch = kPose[1];
  double rollRate = 0, pitchRate = 0;
};

Vector referenceDirection(Pose pose) {
  const double r = pose.roll * kDegree, p = pose.pitch * kDegree;
  return {-std::sin(p), std::sin(r) * std::cos(p), std::cos(r) * std::cos(p)};
}

Vector angles(Vector g) {
  return {std::atan2(g[1], g[2]) / kDegree,
          std::atan2(g[0], std::hypot(g[1], g[2])) / kDegree,
          std::atan2(std::hypot(g[0], g[1]), g[2]) / kDegree};
}

double separation(Vector a, Vector b) {
  const double x = a[1] * b[2] - a[2] * b[1], y = a[2] * b[0] - a[0] * b[2];
  const double z = a[0] * b[1] - a[1] * b[0];
  return std::atan2(std::hypot(x, y, z), a[0] * b[0] + a[1] * b[1] + a[2] * b[2]) / kDegree;
}

Vector toSensor(Vector node) {
  Vector sensor{};
  for (size_t i = 0; i < node.size(); ++i) {
    const auto axis = kMounting[i];
    sensor[std::abs(axis) - 1] = axis < 0 ? -node[i] : node[i];
  }
  return sensor;
}

Vector toNode(Vec3 sensor) {
  const double values[] = {sensor.x, sensor.y, sensor.z};
  Vector node{};
  for (size_t i = 0; i < node.size(); ++i) {
    const auto axis = kMounting[i];
    node[i] = (axis < 0 ? -1 : 1) * values[std::abs(axis) - 1];
  }
  return node;
}

Vector components(Vec3 v) { return {v.x, v.y, v.z}; }
Vec3 vector(Vector v) { return {float(v[0]), float(v[1]), float(v[2])}; }

struct Stats {
  uint32_t n = 0;
  double bias = 0, m2 = 0, maeSum = 0, squareSum = 0;
  double low = std::numeric_limits<double>::infinity(), high = -low;
  double tMean = 0, tM2 = 0, covariance = 0;

  void add(double value, double hours = 0) {
    if (!std::isfinite(value)) return;
    ++n;
    const double change = value - bias, tChange = hours - tMean;
    bias += change / n;
    tMean += tChange / n;
    m2 += change * (value - bias);
    tM2 += tChange * (hours - tMean);
    covariance += tChange * (value - bias);
    low = std::min(low, value);
    high = std::max(high, value);
    maeSum += std::abs(value);
    squareSum += value * value;
  }

  void print() const {
    std::cout << "{\"n\":" << n;
    if (n) {
      std::cout << ",\"bias\":" << bias << ",\"mae\":" << maeSum / n
                << ",\"rmse\":" << std::sqrt(squareSum / n)
                << ",\"max_error\":" << std::max(std::abs(low), std::abs(high))
                << ",\"sd\":" << (n > 1 ? std::sqrt(std::max(0.0, m2) / (n - 1)) : 0)
                << ",\"peak_to_peak\":" << high - low;
      if (tM2 > 0) std::cout << ",\"slope_per_hour\":" << covariance / tM2;
    }
    std::cout << '}';
  }
};

using AxisStats = std::array<Stats, 3>;

void printAxes(const AxisStats& stats) {
  std::cout << '[';
  for (size_t i = 0; i < stats.size(); ++i) {
    if (i) std::cout << ',';
    stats[i].print();
  }
  std::cout << ']';
}

struct Metrics {
  AxisStats rawAngleError, filteredError, accelError, gyroBias;
  Stats temperature, relativeError, injectedJitter, slotDelta;
  uint32_t slots = 0, filtered = 0, faults = 0;
  int64_t lastTimestamp = 0;

  void print(const char* experiment, const char* phase, unsigned checkHour = 0) const {
    std::cout << "{\"record\":\"metrics\",\"experiment\":\"" << experiment
              << "\",\"phase\":\"" << phase << "\",\"checkpoint_hours\":" << checkHour
              << ",\"slots\":" << slots << ",\"filtered\":" << filtered << ",\"injected_faults\":" << faults;
    const std::pair<const char*, const AxisStats&> triples[] = {
      {"raw_error_deg", rawAngleError}, {"filtered_error_deg", filteredError},
      {"sensor_accel_error_g", accelError}, {"sensor_gyro_bias_dps", gyroBias}};
    for (const auto& item : triples) {
      std::cout << ",\"" << item.first << "\":";
      printAxes(item.second);
    }
    const std::pair<const char*, const Stats&> scalars[] = {
      {"die_temperature_c", temperature}, {"relative_error_deg", relativeError},
      {"injected_slot_error_us", injectedJitter}, {"injected_interarrival_us", slotDelta}};
    for (const auto& item : scalars) {
      std::cout << ",\"" << item.first << "\":";
      item.second.print();
    }
    std::cout << "}\n";
  }
};

// A fixed PRNG and bounded, unit-variance approximate normal noise make both runs reproducible.
class Noise {
 public:
  explicit Noise(uint32_t seed) : state_(seed ? seed : 1) {}
  uint32_t next() {
    state_ ^= state_ << 13;
    state_ ^= state_ >> 17;
    state_ ^= state_ << 5;
    return state_;
  }
  double normal() {
    double sum = -3;
    for (int i = 0; i < 6; ++i) sum += (next() >> 8) / 16777216.0;
    return sum * 1.4142135623730951;
  }

 private:
  uint32_t state_;
};

double quantize(double value, double sensitivity) { return std::round(value * sensitivity) / sensitivity; }

struct Frame {
  Sample sample;
  Vector gravity, sensorGravity, sensorRate;
};

class Simulation {
 public:
  Simulation(Profile profile, unsigned seed, bool complementary, std::ostream& trace)
      : profile_(profile), noise_(seed), pipeline_(complementary), trace_(trace) {}

  void prepare(bool useFixtureCompensation);
  void thermal();
  void soak(unsigned hours);

 private:
  Frame sample(Pose pose, double temp, bool vibrating, bool fault = false);
  void measure(Metrics& stats, const Frame& frame, uint32_t slot, bool fault, bool trace);
  void restart();
  bool baselineUnchanged() const;

  const Profile profile_;
  Noise noise_;
  nodeimu::TowerInclination pipeline_;
  imu::SensorCalibration calibration_;
  nodeimu::BaselineRecord baseline_;
  Vector baselineDirection_{};
  std::ostream& trace_;
  unsigned sequence_ = 0;
  unsigned readWarmup_ = 0;
  uint32_t restartCount_ = 0, burstCount_ = 0, recoverySlots_ = 0, maxRecoverySlots_ = 0;
  bool recovering_ = false;
  double preStepRoll_ = NAN, stepT90Seconds_ = -1;
  bool stepTracking_ = false;
};

Frame Simulation::sample(Pose pose, double temp, bool vibrating, bool fault) {
  ++sequence_;
  const int jitter = static_cast<int>(noise_.next() % (2 * profile_.jitter + 1)) - profile_.jitter;
  const uint32_t cycleSlot = sequence_ % kSlotsPerSecond;
  const double clock = sequence_ / double(kSlotsPerSecond);
  const double temperature = 36.53 + quantize(temp - 36.53, 340);
  const double thermal = temperature - 25;
  const double r = pose.roll * kDegree;
  Frame f{};
  f.gravity = referenceDirection(pose);
  f.sensorGravity = toSensor(f.gravity);
  f.sensorRate = toSensor({pose.rollRate, pose.pitchRate * std::cos(r), -pose.pitchRate * std::sin(r)});
  const double wave = vibrating ? profile_.vibration * .2 *
      std::sin(2 * kPi * profile_.vibrationHz * (cycleSlot / double(kSlotsPerSecond) + jitter / 1e6)) : 0;
  const Vector vibration = toSensor({wave, -.4 * wave, .15 * wave});
  Vector a{}, gyro{};
  for (size_t i = 0; i < a.size(); ++i) {
    const double linear = f.sensorGravity[i] + vibration[i];
    a[i] = quantize(profile_.accelGain[i] * linear + profile_.accelOffset[i] +
                    profile_.crossAxis * f.sensorGravity[(i + 1) % 3] + thermal * profile_.accelThermal[i] +
                    noise_.normal() * profile_.accelNoise, profile_.accelSensitivity);
    // The upstream 120 s warm-up drift is not extrapolated over 72 hours.
    gyro[i] = quantize(f.sensorRate[i] + profile_.gyroBias[i] + std::min(clock, 120.0) * profile_.gyroDrift[i] +
                       thermal * profile_.gyroThermal[i] + noise_.normal() * profile_.gyroNoise,
                       profile_.gyroSensitivity);
  }
  f.sample.timeUs = int64_t(sequence_) * config::kSampleIntervalUs + jitter;
  f.sample.sequence = sequence_;
  f.sample.status = fault ? imu::SampleStatus::I2cError : imu::SampleStatus::Valid;
  f.sample.accelerationG = vector(a);
  f.sample.gyroDps = vector(gyro);
  f.sample.temperatureC = float(temperature);
  return f;
}

void Simulation::prepare(bool useFixtureCompensation) {
#ifndef NODE_ENV_LEGACY
  if (useFixtureCompensation) {
    // An oracle verifies the correction against this synthetic model only.
    // These values never enter production configuration or NVS.
    imu::CalibrationData data;
    data.thermal = {vector(profile_.accelThermal), vector(profile_.gyroThermal), 25, 25, 40};
    if (!data.thermal.valid() || !calibration_.load(data))
      throw std::runtime_error("Synthetic thermal profile rejected");
  }
#else
  if (useFixtureCompensation) throw std::runtime_error("Prior firmware does not support this comparison");
#endif
  nodeimu::BaselineCapture capture;
  auto frame = sample({}, 25, false);
  calibration_.start(frame.sample.timeUs);
  for (unsigned i = 0; i <= config::kCalibrationSamples + kSlotsPerSecond && calibration_.active(); ++i) {
    calibration_.update(frame.sample);
    frame = sample({}, 25, false);
  }
  if (!calibration_.data().gyroConfirmed ||
      !capture.start(frame.sample.timeUs, calibration_.data().gyroConfirmed))
    throw std::runtime_error("Synthetic calibration or baseline start rejected");
  for (unsigned i = 0; i < 45 * kSlotsPerSecond; ++i) {
    const auto estimate = pipeline_.update(frame.sample, calibration_.data());
    capture.observe(frame.sample, estimate, calibration_.data(), true, true, false, frame.sample.timeUs);
    if (capture.takeWrite(nodeimu::baselineFrame(calibration_.data()), baseline_)) {
      if (!nodeimu::writeBaseline(baseline_)) throw std::runtime_error("Mock baseline write failed");
      capture.finishWrite(true);
      baselineDirection_ = referenceDirection({baseline_.angles.roll, -baseline_.angles.pitch});
      if (capture.view(baseline_.frame).confirmed) return;
    }
    frame = sample({}, 25, false);
  }
  throw std::runtime_error("Synthetic baseline capture rejected");
}

bool Simulation::baselineUnchanged() const {
  nodeimu::BaselineRecord stored;
  return nodeimu::readBaseline(stored) && stored.samples == baseline_.samples && stored.frame == baseline_.frame &&
         stored.angles.roll == baseline_.angles.roll && stored.angles.pitch == baseline_.angles.pitch &&
         stored.angles.tilt == baseline_.angles.tilt;
}

void Simulation::restart() {
  ++restartCount_;
  if (!baselineUnchanged()) throw std::runtime_error("Baseline changed after estimator restart");
  pipeline_.interrupt();
  calibration_.load(calibration_.forStorage());
}

void Simulation::measure(Metrics& stats, const Frame& f, uint32_t slot, bool fault, bool trace) {
  ++stats.slots;
  stats.faults += fault;
  const double time = slot / double(kSlotsPerHour);
  stats.injectedJitter.add(f.sample.timeUs - int64_t(f.sample.sequence) * config::kSampleIntervalUs);
  if (stats.lastTimestamp) stats.slotDelta.add(f.sample.timeUs - stats.lastTimestamp);
  stats.lastTimestamp = f.sample.timeUs;
  const auto result = pipeline_.update(f.sample, calibration_.data());
  if (fault || !result.valid()) {
    ++readWarmup_;
    if (recovering_ && !fault) ++recoverySlots_;
  } else {
    ++stats.filtered;
    if (recovering_) {
      maxRecoverySlots_ = std::max(maxRecoverySlots_, recoverySlots_);
      recovering_ = false;
    }
  }
  if (fault) return;

  stats.temperature.add(f.sample.temperatureC, time);
  const auto rawAngles = angles(toNode(f.sample.accelerationG));
  const auto reference = angles(f.gravity);
  const auto accel = components(f.sample.accelerationG), gyro = components(f.sample.gyroDps);
  Vector gyroBias{}, accelError{};
  for (size_t i = 0; i < reference.size(); ++i) {
    accelError[i] = accel[i] - f.sensorGravity[i];
    gyroBias[i] = gyro[i] - f.sensorRate[i];
    stats.accelError[i].add(accelError[i], time);
    stats.gyroBias[i].add(gyroBias[i], time);
    stats.rawAngleError[i].add(rawAngles[i] - reference[i], time);
  }
  const Vector estimate{result.absolute.roll, nodeimu::legacyPitch(result), result.absolute.tilt};
  if (result.valid()) {
    for (size_t i = 0; i < reference.size(); ++i) stats.filteredError[i].add(estimate[i] - reference[i], time);
    const double relative = separation(baselineDirection_, components(result.gravity));
    stats.relativeError.add(relative - separation(referenceDirection({}), f.gravity), time);
    constexpr uint32_t kStepSlot = 47 * kSlotsPerHour + kSlotsPerHour / 2;
    if (slot == kStepSlot - 1) preStepRoll_ = estimate[0];
    if (stepTracking_ && stepT90Seconds_ < 0 && estimate[0] - preStepRoll_ >= .45)
      stepT90Seconds_ = (slot - kStepSlot) / double(kSlotsPerSecond);
  }
  if (trace) {
    trace_ << slot / double(kSlotsPerSecond) << ',' << f.sample.temperatureC << ',' << result.valid();
    for (const auto& axes : {reference, rawAngles, estimate, accelError, gyroBias})
      for (const auto value : axes) trace_ << ',' << value;
    trace_ << '\n';
  }
}

void Simulation::thermal() {
  struct Phase { const char* name; double start, end; unsigned seconds; };
  constexpr Phase phases[] = {
    {"25C_initial", 25, 25, 60}, {"25_to_30C", 25, 30, 120}, {"30C", 30, 30, 60},
    {"30_to_35C", 30, 35, 120}, {"35C", 35, 35, 60}, {"35_to_40C", 35, 40, 120},
    {"40C", 40, 40, 60}, {"40_to_25C", 40, 25, 180}, {"25C_return", 25, 25, 60},
    {"25_to_40C_cycle2", 25, 40, 180}, {"40_to_25C_cycle2", 40, 25, 180},
    {"25C_cycle2_return", 25, 25, 60}
  };
  uint32_t total = 0;
  for (const auto& phase : phases) {
    Metrics metrics;
    const uint32_t slots = phase.seconds * kSlotsPerSecond;
    for (uint32_t i = 0; i < slots; ++i) {
      const double temp = phase.start + (phase.end - phase.start) * i / std::max(1u, slots - 1);
      measure(metrics, sample({}, temp, false), total++, false, i % kSlotsPerSecond == 0);
    }
    metrics.print("thermal", phase.name);
  }
  if (!baselineUnchanged()) throw std::runtime_error("Baseline changed during thermal replay");
  std::cout << "{\"record\":\"baseline\",\"experiment\":\"thermal\",\"samples\":" << baseline_.samples
            << ",\"unchanged\":true}\n";
}

void Simulation::soak(unsigned hours) {
  constexpr unsigned checkpoints[] = {1, 6, 24, 48, 72};
  constexpr uint32_t step = 47 * kSlotsPerHour + kSlotsPerHour / 2;
  Metrics cumulative;
  for (uint32_t slot = 0; slot < hours * kSlotsPerHour; ++slot) {
    const uint32_t withinHour = slot % kSlotsPerHour;
    const uint32_t withinCycle = slot % (6 * kSlotsPerHour);
    const double cycle = withinCycle / double(6 * kSlotsPerHour);
    const double temperature = 25 + 15 * (1 - std::abs(2 * cycle - 1));
    const bool vibrating = (withinHour >= 600 * kSlotsPerSecond && withinHour < 900 * kSlotsPerSecond);
    const uint32_t shortGap = 1200 * kSlotsPerSecond, longGap = 2400 * kSlotsPerSecond;
    const bool fault = (withinHour >= shortGap && withinHour < shortGap + 3) ||
                       (withinHour >= longGap && withinHour < longGap + kSlotsPerSecond);
    if (withinHour == shortGap || withinHour == longGap) {
      ++burstCount_;
      recovering_ = true;
      recoverySlots_ = 0;
      if (withinHour == longGap) pipeline_.interrupt();
    }
    if (slot == 36 * kSlotsPerHour) restart();

    Pose pose;
    const double ramp = std::clamp((double(slot) - 24 * kSlotsPerHour) / kSlotsPerHour, 0.0, 1.0);
    pose.roll += .30 * ramp;
    pose.pitch -= .20 * ramp;
    if (ramp > 0 && ramp < 1) {
      pose.rollRate = .30 / 3600;
      pose.pitchRate = -.20 / 3600;
    }
    stepTracking_ = slot >= step;
    if (stepTracking_) pose.roll += .50;
    measure(cumulative, sample(pose, temperature, vibrating, fault), slot, fault,
            slot % (60 * kSlotsPerSecond) == 0 || (slot >= step && slot < step + 2 * kSlotsPerSecond));

    if ((slot + 1) % kSlotsPerHour) continue;
    const unsigned hour = (slot + 1) / kSlotsPerHour;
    if (std::find(std::begin(checkpoints), std::end(checkpoints), hour) == std::end(checkpoints) && hour != hours)
      continue;
    if (!baselineUnchanged()) throw std::runtime_error("Baseline changed during soak replay");
    cumulative.print("soak", "cumulative", hour);
    std::cout << "{\"record\":\"recovery\",\"checkpoint_hours\":" << hour << ",\"baseline_unchanged\":true"
              << ",\"baseline_samples\":" << baseline_.samples << ",\"simulated_restarts\":" << restartCount_
              << ",\"i2c_bursts\":" << burstCount_ << ",\"max_valid_input_slots_before_output\":" << maxRecoverySlots_
              << ",\"unavailable_output_slots\":" << readWarmup_;
    if (stepT90Seconds_ >= 0) std::cout << ",\"step_t90_s\":" << stepT90Seconds_;
    std::cout << "}\n";
  }
}
} // namespace

int main(int argc, char** argv) {
  try {
    const bool compensated = argc == 6 && std::strcmp(argv[5], "--fixture-compensation") == 0;
    if (argc != 5 && !compensated)
      throw std::runtime_error("Usage: runner thermal|soak hours seed trace.csv [--fixture-compensation]");
    const auto profile = readProfile();
    const bool thermal = std::strcmp(argv[1], "thermal") == 0;
    if (!thermal && std::strcmp(argv[1], "soak")) throw std::runtime_error("Unknown mode");
    const unsigned hours = std::stoul(argv[2]), seed = std::stoul(argv[3]);
    if (hours < 1 || hours > 72) throw std::runtime_error("Duration must be 1-72 hours");
    std::ofstream trace(argv[4]);
    if (!trace) throw std::runtime_error("Cannot open the CSV trace");
    trace << "elapsed_s,die_temperature_c,valid,ref_roll,ref_pitch_y,ref_spatial_tilt,raw_roll,raw_pitch_y,"
             "raw_spatial_tilt,filtered_roll,filtered_pitch_y,filtered_spatial_tilt,sensor_accel_error_x_g,"
             "sensor_accel_error_y_g,sensor_accel_error_z_g,sensor_gyro_bias_x_dps,sensor_gyro_bias_y_dps,"
             "sensor_gyro_bias_z_dps\n" << std::setprecision(9);
    std::cout << std::setprecision(9);
    const auto start = std::chrono::steady_clock::now();
    Simulation replay(profile, seed, config::kUseComplementaryGravity, trace);
    replay.prepare(compensated);
    if (thermal) replay.thermal();
    else replay.soak(hours);
    trace.flush();
    if (!trace) throw std::runtime_error("Failed to write the CSV trace");
    const double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    std::cout << "{\"record\":\"host\",\"pipeline_bytes\":" << sizeof(nodeimu::TowerInclination)
              << ",\"wall_s\":" << elapsed << "}\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
