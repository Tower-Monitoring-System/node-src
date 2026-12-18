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

int run(Stage selected, tilt::Mounting mounting) {
  if (!mounting.valid()) throw std::runtime_error("Invalid comparison mounting");
#ifdef REFERENCE_BUILD
  FilterSettings settings;
  settings.mounting = mounting;
  InclinationPipeline pipeline(settings);
#else
  if (selected != nodeimu::kProductionStage || mounting.x != config::kMountingX ||
      mounting.y != config::kMountingY || mounting.z != config::kMountingZ)
    throw std::runtime_error("Wrong configured Node stage or mounting");
  nodeimu::TowerInclination pipeline;
#endif
  SensorCalibration calibration;
  double faceSum[6]{};
  unsigned faceCount[6]{}, lastPhase = 0, samples = 0;
  double totalUs = 0, maxUs = 0;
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
      const auto absolute = ref.usable(selected) ? ref.stages[selected] : Angles{};
#else
      const auto measured = pipeline.update(sample, calibration.data());
      const auto absolute = measured.absolute;
#endif
      const auto elapsed = std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - start).count();
      ++samples;
      totalUs += elapsed;
      if (elapsed > maxUs) maxUs = elapsed;
      std::printf("%u,%.9g,%.9g,%.9g", seq, absolute.roll, absolute.pitch, absolute.tilt);
#ifndef REFERENCE_BUILD
      const float pitch = measured.valid ? nodeimu::legacyPitch(measured) : NAN;
      const float yaw = measured.valid ? measured.yawDegrees : NAN;
      std::printf(",%.9g,%.9g", pitch, yaw);
#endif
      std::putchar('\n');
    }
    lastPhase = phase;
  }
  if (!samples) throw std::runtime_error("No orientation samples");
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
    if (argc != 5) throw std::runtime_error("Pass the comparison stage ID and mounting axes");
    const int stage = std::atoi(argv[1]);
    if (stage < 0 || stage >= StageCount) throw std::runtime_error("Invalid comparison stage");
    const tilt::Mounting mounting{int8_t(std::atoi(argv[2])), int8_t(std::atoi(argv[3])), int8_t(std::atoi(argv[4]))};
    return run(static_cast<Stage>(stage), mounting);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
