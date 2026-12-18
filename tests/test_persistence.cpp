#include "SensorCalibration/CalibrationStore.h"
#include <Preferences.h>
#include <cassert>
#include <cstdio>

namespace {
imu::Vec3 sensorReading(imu::Vec3 v) {
  return {.021f + .98f * v.x + .012f * v.y - .004f * v.z,
          -.018f - .013f * v.x + 1.02f * v.y + .009f * v.z,
          .027f + .007f * v.x - .006f * v.y + 1.01f * v.z};
}

void verifyCorrection(const imu::AccelCalibration& calibration) {
  const imu::Vec3 reference{.3f, -.4f, .8660254f};
  const auto corrected = calibration.apply(sensorReading(reference));
  assert(fabsf(reference.x - corrected.x) < 1e-6f);
  assert(fabsf(reference.y - corrected.y) < 1e-6f);
  assert(fabsf(reference.z - corrected.z) < 1e-6f);
}
} // namespace

int main() {
  using namespace imu;
  CalibrationData expected;
  expected.accel = {{.012f, -.023f, .031f}, {.997f, 1.002f, 1.003f}};
  expected.accelConfirmed = expected.gyroConfirmed = true;
  expected.gyroBiasDps = {.22f, -.16f, .08f};
  expected.gyroBiasTemperatureC = 28;
  assert(writeCalibration(expected));
  const auto firstWrite = mock::nvsWrites;
  assert(writeCalibration(expected) && mock::nvsWrites == firstWrite);
  CalibrationData restored;
  assert(readCalibration(restored) && restored.gyroConfirmed);
  SensorCalibration boot;
  assert(boot.load(restored) && boot.data().accelConfirmed && !boot.data().gyroConfirmed);
  assert(boot.data().accel.offsetG.x == expected.accel.offsetG.x &&
         boot.data().accel.scale.z == expected.accel.scale.z);
  auto& coefficients = mock::nvs.at("imu-cal/coefficients");
  assert(coefficients.size() == 52 && coefficients[0] == 1 && restored.accel.crossAxis.empty());
  coefficients[0] ^= 1;
  assert(!readCalibration(restored));
  coefficients[0] ^= 1;

  assert(readCalibration(restored) && restored.accel.offsetG.y == expected.accel.offsetG.y);
  const auto original = coefficients;
  auto updated = expected;
  updated.accel.offsetG.y += .01f;
  mock::failWrite = true;
  assert(!writeCalibration(updated));
  assert(coefficients == original && mock::nvsWrites == firstWrite);
  assert(readCalibration(restored) && restored.accel.offsetG.y == expected.accel.offsetG.y);
  mock::failWrite = false;
  assert(writeCalibration(updated));
  assert(readCalibration(restored) && restored.accel.offsetG.y == updated.accel.offsetG.y);
  Vec3 faces[] = {sensorReading({1, 0, 0}), sensorReading({-1, 0, 0}),
                sensorReading({0, 1, 0}), sensorReading({0, -1, 0}),
                sensorReading({0, 0, 1}), sensorReading({0, 0, -1})};
  assert(AccelCalibration::fromSixFaces(faces, updated.accel));
  assert(!updated.accel.crossAxis.empty());
  verifyCorrection(updated.accel);
  const auto matrix = updated.accel;
  const auto faceX = faces[0];
  faces[0] = faces[1];
  faces[1] = faceX;
  assert(!AccelCalibration::fromSixFaces(faces, updated.accel));
  faces[0].x = NAN;
  assert(!AccelCalibration::fromSixFaces(faces, updated.accel));
  assert(updated.accel.crossAxis == matrix.crossAxis);

  assert(writeCalibration(updated));
  assert(coefficients.size() == 76 && coefficients[0] == 2);
  const auto matrixWrites = mock::nvsWrites;
  assert(writeCalibration(updated) && mock::nvsWrites == matrixWrites);
  assert(readCalibration(restored) && boot.load(restored));
  assert(boot.data().accelConfirmed && !boot.data().gyroConfirmed);
  verifyCorrection(boot.data().accel);
  assert(boot.forStorage().gyroConfirmed && restored.gyroBiasDps.x == expected.gyroBiasDps.x);
  coefficients[48] ^= 1;
  assert(!readCalibration(restored));
  coefficients[48] ^= 1;
  mock::failWrite = true;
  assert(!writeCalibration(expected));
  assert(readCalibration(restored) && restored.accel.crossAxis == matrix.crossAxis);
  mock::failWrite = false;
  assert(writeCalibration(expected) && coefficients.size() == 52);
  assert(readCalibration(restored) && restored.accel.crossAxis.empty());
  TemperatureProfile profile{{.0002f,-.0001f,.0003f}, {.02f,-.01f,.015f}, 25, 27, 40};
  TemperatureProfile recovered;
  assert(profile.valid() && writeTemperatureProfile(41, profile));
  const auto wroteProfile = mock::nvsWrites;
  assert(writeTemperatureProfile(41, profile) && mock::nvsWrites == wroteProfile);
  assert(!readTemperatureProfile(42, recovered) && readTemperatureProfile(41, recovered));
  restored.thermal = recovered;
  assert(boot.load(restored) && !boot.data().gyroConfirmed);
  assert(boot.data().thermal.referenceC == 27 && boot.data().thermal.gyroDpsPerC.z == .015f);

  Sample sample;
  sample.accelerationG = {.1f,.2f,.9f};
  sample.gyroDps = {.5f,.4f,-.2f};
  sample.temperatureC = 35;
  const auto expectedAccel = restored.accel.apply({.1f-.0002f*8,.2f+.0001f*8,.9f-.0003f*8});
  assert(fabsf(restored.acceleration(sample).x - expectedAccel.x) < 1e-6f);
  assert(fabsf(restored.gyroscope(sample).x - (.5f-.22f-.02f*7)) < 1e-6f);
  sample.temperatureC = 44;
  const auto boundedCorrection = restored.acceleration(sample);
  sample.temperatureC = 40;
  assert(restored.acceleration(sample).x == boundedCorrection.x);
  sample.temperatureC = NAN;
  assert(restored.acceleration(sample).y == restored.accel.apply(sample.accelerationG).y);

  mock::failWrite = true;
  profile.referenceC = 30;
  assert(!writeTemperatureProfile(41, profile) && readTemperatureProfile(41, recovered) && recovered.referenceC == 27);
  mock::failWrite = false;
  mock::nvs.at("imu-cal/thermal")[10] ^= 1;
  assert(!readTemperatureProfile(41, recovered) && readCalibration(restored));
  assert(clearTemperatureProfile() && !readTemperatureProfile(41, recovered));
  assert(readCalibration(restored) && restored.thermal.maxC == restored.thermal.minC);
  std::puts("Calibration and thermal NVS, frame/CRC checks, fallback and write rollback passed");
}
