#include "BaselineStore.h"
#include "SensorCalibration/CalibrationStore.h"
#include <Preferences.h>
#include <cassert>
#include <cstdio>

int main() {
  using namespace imu;
  using namespace nodeimu;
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
  assert(sameAccelerometer(boot.data().accel, expected.accel));
  auto& coefficients = mock::nvs.at("imu-cal/coefficients");
  coefficients[0] ^= 1;
  assert(!readCalibration(restored));
  coefficients[0] ^= 1;

  Baseline b, result;
  b.source = StandaloneKalman;
  b.valid = stageBit(StandaloneKalman) | stageBit(Final);
  b.gravity[StandaloneKalman] = tilt::gravityVector({2, -1, NAN});
  b.gravity[Final] = tilt::gravityVector({0, 90, NAN});
  assert(writeBaseline(expected, b));
  assert(readBaseline(boot.data(), result) && result.valid == b.valid);
  assert(isnan(result.angles[Final].roll) && result.angles[Final].tilt == 90);
  const auto relative = result.relative(StandaloneKalman, tilt::fromGravity(b.gravity[StandaloneKalman]),
                                       b.gravity[StandaloneKalman]);
  assert(fabsf(relative.tilt) < 1e-6f);

  auto wrong = expected;
  wrong.accel.scale.x += .001f;
  assert(!readBaseline(wrong, result));
  auto& blob = mock::nvs.at("tower-imu/baseline");
  blob[24] ^= 1;
  assert(!readBaseline(expected, result));
  blob[24] ^= 1;

  b.gravity[StandaloneKalman] = {0, 0, 0};
  assert(!writeBaseline(expected, b));
  assert(advanceCalibrationRevision());
  assert(!readBaseline(expected, result)); // Even reverting to byte-identical coefficients needs a new baseline.
  assert(readCalibration(restored) && sameAccelerometer(restored.accel, expected.accel));

  b.gravity[StandaloneKalman] = tilt::gravityVector({2, -1, NAN});
  assert(writeBaseline(expected, b));
  mock::failWrite = true;
  b.gravity[StandaloneKalman] = tilt::gravityVector({20, -1, NAN});
  assert(!writeBaseline(expected, b));
  assert(readBaseline(expected, result) && fabsf(result.angles[StandaloneKalman].roll - 2) < .001f);
  std::puts("CalibrationStore CRC, NVS write deduplication, baseline revision and failure rollback passed");
}
