#include "TowerInclination.h"
#include <chrono>
#include <cstdio>
#include <cstring>
#include <stdexcept>

namespace {
using namespace imu;

AccelCalibration fitAccelerometer(const double (&sums)[6][3], const unsigned (&counts)[6], bool legacy) {
  double means[6][3]{};
  for (unsigned face = 0; face < 6; ++face) {
    if (!counts[face]) throw std::runtime_error("Missing calibration face");
    for (unsigned axis = 0; axis < 3; ++axis) means[face][axis] = sums[face][axis] / counts[face];
  }
#ifndef BEFORE_BUILD
  if (!legacy) {
    Vec3 faces[6];
    for (unsigned face = 0; face < 6; ++face)
      faces[face] = {float(means[face][0]), float(means[face][1]), float(means[face][2])};
    AccelCalibration fitted;
    if (!AccelCalibration::fromSixFaces(faces, fitted))
      throw std::runtime_error("Six-face matrix calibration rejected");
    return fitted;
  }
#else
  if (!legacy) throw std::runtime_error("Previous firmware supports legacy calibration only");
#endif
  float bias[3], scale[3];
  for (unsigned axis = 0; axis < 3; ++axis) {
    const double plus = means[2 * axis][axis], minus = means[2 * axis + 1][axis];
    bias[axis] = float((plus + minus) / 2);
    scale[axis] = float(2 / (plus - minus));
  }
  return {{bias[0], bias[1], bias[2]}, {scale[0], scale[1], scale[2]}};
}

int run(bool legacy, bool complementary, bool compareFilters) {
#ifdef BEFORE_BUILD
  (void)complementary;
  (void)compareFilters;
  nodeimu::TowerInclination pipeline;
#else
  nodeimu::TowerInclination pipeline(complementary);
#endif
  SensorCalibration calibration;
  double faceSum[6][3]{};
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
        for (unsigned axis = 0; axis < 3; ++axis) faceSum[phase - 1][axis] += a[axis];
        ++faceCount[phase - 1];
      }
    } else if (phase == 7) {
      if (lastPhase != 7) {
        if (!compareFilters && !calibration.setAccelerometer(fitAccelerometer(faceSum, faceCount, legacy)))
          throw std::runtime_error("Accelerometer calibration rejected");
        calibration.start(now);
      }
      if (calibration.active()) calibration.update(sample);
    } else {
      if (!calibration.data().gyroConfirmed) throw std::runtime_error("Gyro calibration did not finish");
      const auto start = std::chrono::steady_clock::now();
      const auto measured = pipeline.update(sample, calibration.data());
      const auto elapsed = std::chrono::duration<double, std::micro>(
          std::chrono::steady_clock::now() - start).count();
      ++samples;
      totalUs += elapsed;
      if (elapsed > maxUs) maxUs = elapsed;
#ifdef BEFORE_BUILD
      const float pitch = measured.absolute.pitch;
#else
      const float pitch = compareFilters ? nodeimu::legacyPitch(measured) : measured.absolute.pitch;
#endif
      std::printf("%u,%.9g,%.9g,%.9g\n", seq, measured.absolute.roll, pitch, measured.absolute.tilt);
    }
    lastPhase = phase;
  }
  if (!samples) throw std::runtime_error("No orientation samples");
  std::fprintf(stderr, "{\"frames\":%u,\"total_us\":%.9g,\"max_us\":%.9g}\n", samples, totalUs, maxUs);
  return 0;
}
} // namespace

int main(int argc, char** argv) {
  if (argc == 2 && std::strcmp(argv[1], "--describe") == 0) {
    std::printf("{\"interval_us\":%u,\"gyro_samples\":%u,\"mounting\":[%d,%d,%d],\"adapter_bytes\":%zu}\n",
                config::kSampleIntervalUs, config::kCalibrationSamples,
                config::kMountingX, config::kMountingY, config::kMountingZ, sizeof(nodeimu::TowerInclination));
    return 0;
  }
  try {
    const bool legacy = argc == 2 && std::strcmp(argv[1], "--legacy") == 0;
    const bool complementary = argc == 2 && std::strcmp(argv[1], "--complementary") == 0;
    const bool compareFilters = complementary || (argc == 2 && std::strcmp(argv[1], "--standalone") == 0);
    if (argc != 1 && !legacy && !compareFilters) throw std::runtime_error("Unexpected benchmark arguments");
    return run(legacy, complementary, compareFilters);
  } catch (const std::exception& error) {
    std::fprintf(stderr, "%s\n", error.what());
    return 1;
  }
}
