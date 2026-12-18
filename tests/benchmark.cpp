#include "InclinationPipeline/InclinationPipeline.h"
#ifndef REFERENCE_BUILD
#include "TowerInclination.h"
#endif
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <stdexcept>

namespace {
using namespace imu;

void print(Angles angles) { std::printf(",%.9g,%.9g,%.9g", angles.roll, angles.pitch, angles.tilt); }

int run(Stage selected) {
#ifdef REFERENCE_BUILD
  InclinationPipeline pipeline;
#else
  if (selected != nodeimu::kProductionStage) throw std::runtime_error("Wrong configured Node stage");
  nodeimu::TowerInclination pipeline;
#endif
  SensorCalibration calibration;
  double faceSum[6]{};
  unsigned faceCount[6]{}, lastPhase = 0, samples = 0;
  double totalUs = 0, maxUs = 0;
  Baseline baseline;
  bool started = false;
  for (;;) {
    unsigned phase, seq, status;
    long long now;
    Sample sample;
    const int fields = std::scanf("%u %u %lld %u %f %f %f %f %f %f %f", &phase, &seq, &now, &status,
        &sample.accelerationG.x, &sample.accelerationG.y, &sample.accelerationG.z,
        &sample.gyroDps.x, &sample.gyroDps.y, &sample.gyroDps.z, &sample.temperatureC);
    if (fields == EOF) break;
    if (fields != 11 || phase < 1 || phase > 10 || status > unsigned(SampleStatus::GyroSaturated))
      throw std::runtime_error("Invalid benchmark fixture");
    sample.sequence = seq;
    sample.timeUs = now;
    sample.status = static_cast<SampleStatus>(status);
    if (phase <= 6) {
      if (sample.status == SampleStatus::Valid) {
        const float a[] = {sample.accelerationG.x, sample.accelerationG.y, sample.accelerationG.z};
        faceSum[phase - 1] += a[(phase - 1) / 2];
        ++faceCount[phase - 1];
      }
    } else if (phase == 7) {
      if (lastPhase != 7) {
        float bias[3], scale[3];
        for (unsigned axis = 0; axis < 3; ++axis) {
          const unsigned pos = 2 * axis, neg = pos + 1;
          if (!faceCount[pos] || !faceCount[neg]) throw std::runtime_error("Missing calibration face");
          const double plus = faceSum[pos] / faceCount[pos], minus = faceSum[neg] / faceCount[neg];
          bias[axis] = float((plus + minus) / 2);
          scale[axis] = float(2 / (plus - minus));
        }
        if (!calibration.setAccelerometer({{bias[0], bias[1], bias[2]}, {scale[0], scale[1], scale[2]}}))
          throw std::runtime_error("Accelerometer calibration rejected");
        calibration.start(now);
      }
      if (calibration.active()) calibration.update(sample);
    } else {
      if (!calibration.data().gyroConfirmed) throw std::runtime_error("Gyro calibration did not finish");
      const auto start = std::chrono::steady_clock::now();
#ifdef REFERENCE_BUILD
      const auto ref = pipeline.update(sample, calibration.data(), selected);
#else
      const auto measured = pipeline.update(sample, calibration.data());
      const auto& ref = pipeline.referenceFrame();
#endif
      const auto elapsed = std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - start).count();
      if (phase == 8) {
#ifdef REFERENCE_BUILD
        if (!started && ref.ready && ref.stable) started = pipeline.startBaseline(ref, now, selected);
        if (pipeline.baselineProgress().state == BaselineState::Complete) baseline = pipeline.baseline();
#else
        if (!started) started = pipeline.startBaseline(now);
        if (pipeline.takeCompletedBaseline(baseline)) pipeline.setCommissionedBaseline(baseline);
#endif
      } else {
        if (baseline.valid != kAllStages) throw std::runtime_error("Baseline did not capture every stage");
        ++samples;
        totalUs += elapsed;
        if (elapsed > maxUs) maxUs = elapsed;
        std::printf("%u", seq);
        for (unsigned i = 0; i < StageCount; ++i) {
          const auto stage = static_cast<Stage>(i);
          const auto absolute = ref.usable(stage) ? ref.stages[i] : Angles{};
          const auto relative = ref.usable(stage) ? baseline.relative(stage, absolute, ref.gravity[i]) : Angles{};
          print(absolute);
          print(relative);
        }
#ifdef REFERENCE_BUILD
        print(ref.usable(selected) ? ref.stages[selected] : Angles{});
        print(ref.usable(selected) ? ref.relative : Angles{});
#else
        print(measured.absolute);
        print(measured.relative);
#endif
        std::putchar('\n');
      }
    }
    lastPhase = phase;
  }
  if (!samples) throw std::runtime_error("No post-baseline samples");
  std::fprintf(stderr, "{\"frames\":%u,\"total_us\":%.9g,\"max_us\":%.9g}\n", samples, totalUs, maxUs);
  return 0;
}
} // namespace

int main(int argc, char** argv) {
  if (argc == 2 && argv[1][0] == '-') {
#ifndef REFERENCE_BUILD
    std::printf("{\"interval_us\":%u,\"gyro_samples\":%u,\"baseline_timeout_ms\":%u,"
                "\"mounting\":[%d,%d,%d],\"stage\":%u,\"adapter_bytes\":%zu}\n",
                config::kSampleIntervalUs, config::kCalibrationSamples, config::kBaselineCaptureTimeoutMs,
                config::kMountingX, config::kMountingY, config::kMountingZ,
                unsigned(nodeimu::kProductionStage), sizeof(nodeimu::TowerInclination));
#endif
    return 0;
  }
  try {
    if (argc != 2) throw std::runtime_error("Pass the comparison stage ID");
    const int stage = std::atoi(argv[1]);
    if (stage < 0 || stage >= StageCount) throw std::runtime_error("Invalid comparison stage");
    return run(static_cast<Stage>(stage));
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
