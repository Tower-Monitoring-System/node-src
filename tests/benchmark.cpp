#include "TowerInclination.h"
#include <cstdio>
#include <stdexcept>

namespace {
using namespace imu;

void print(Angles angles) { std::printf(",%.9g,%.9g,%.9g", angles.roll, angles.pitch, angles.tilt); }

int run() {
  nodeimu::TowerInclination pipeline;
  SensorCalibration calibration;
  double faceSum[6]{}, baselineSum[3]{};
  unsigned faceCount[6]{}, lastPhase = 0, previousBaselineCount = 0;
  Vec3 standaloneBaseline;
  Angles baselineAngles;
  while (true) {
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
      const auto frame = pipeline.update(sample, calibration.data());
      const auto stand = frame.standaloneGravity;
      if (phase == 8) {
        const unsigned n = frame.baselineSamples;
        if (n < previousBaselineCount) for (double& sum : baselineSum) sum = 0;
        if (n > previousBaselineCount) {
          baselineSum[0] += stand.x;
          baselineSum[1] += stand.y;
          baselineSum[2] += stand.z;
          if (n == config::kBaselineCaptureSamples) {
            standaloneBaseline = tilt::normalized({float(baselineSum[0]), float(baselineSum[1]),
                                                   float(baselineSum[2])});
            baselineAngles = tilt::fromGravity(standaloneBaseline);
          }
        }
        previousBaselineCount = n;
      } else {
        if (!tilt::hasDirection(standaloneBaseline)) throw std::runtime_error("Baseline did not finish");
        const Angles standalone = tilt::fromGravity(stand);
        const Angles relative{tilt::wrap180(standalone.roll - baselineAngles.roll),
            standalone.pitch - baselineAngles.pitch, tilt::separation(standaloneBaseline, stand)};
        std::printf("%u,%u", seq, unsigned(frame.vibrating));
        print(standalone);
        print(relative);
        print(frame.absolute);
        print(frame.relative);
        std::putchar('\n');
      }
    }
    lastPhase = phase;
  }
  return 0;
}
} // namespace

int main(int argc, char**) {
  if (argc > 1) {
    std::printf("{\"interval_us\":%u,\"gyro_samples\":%u,\"baseline_timeout_ms\":%u,"
                "\"mounting\":[%d,%d,%d],\"pipeline_bytes\":%zu}\n",
                config::kSampleIntervalUs, config::kCalibrationSamples, 15000U,
                config::kMountingX, config::kMountingY, config::kMountingZ, sizeof(nodeimu::TowerInclination));
    return 0;
  }
  try {
    return run();
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
