#include "SensorCalibration/CalibrationStore.h"
#include <Preferences.h>
#include <cassert>
#include <cstdio>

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
  std::puts("Calibration CRC, write deduplication, restart restore and failed write rollback passed");
}
