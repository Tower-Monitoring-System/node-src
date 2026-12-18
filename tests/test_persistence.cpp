#include "BaselineStore.h"
#include "SensorCalibration/CalibrationStore.h"
#include <Preferences.h>
#include <cassert>
#include <cstdio>
#include <cstring>

namespace {
// The stored layout has four 32-bit fields before the mounting triplet.
constexpr size_t kMountOffset = 4 * sizeof(uint32_t);

uint32_t recordCrc(const std::vector<uint8_t>& bytes) {
  uint32_t value = 0xffffffffu;
  for (size_t i = 0; i < bytes.size() - sizeof(value); ++i) {
    value ^= bytes[i];
    for (unsigned j = 0; j < 8; ++j) {
      const bool low = (value & 1u) != 0u;
      value >>= 1;
      if (low) value ^= 0xedb88320u;
    }
  }
  return ~value;
}
} // namespace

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

  // Present an internally consistent baseline from another firmware mounting.
  const auto original = blob;
  uint32_t originalCrc = 0;
  std::memcpy(&originalCrc, original.data() + original.size() - sizeof(originalCrc), sizeof(originalCrc));
  assert(recordCrc(original) == originalCrc);
  const bool alreadySideways = config::kMountingX == 2 && config::kMountingY == 3 && config::kMountingZ == 1;
  const int32_t newAxes[] = {alreadySideways ? -1 : 2, alreadySideways ? 2 : 3, alreadySideways ? -3 : 1};
  std::memcpy(blob.data() + kMountOffset, newAxes, sizeof(newAxes));
  const uint32_t alternateCrc = recordCrc(blob);
  std::memcpy(blob.data() + blob.size() - sizeof(alternateCrc), &alternateCrc, sizeof(alternateCrc));
  const auto incompatibleRecord = blob;
  const auto writesBeforeCheck = mock::nvsWrites;
  assert(!readBaseline(expected, result));
  assert(mock::nvsWrites == writesBeforeCheck && blob == incompatibleRecord);
  assert(readCalibration(restored) && sameAccelerometer(restored.accel, expected.accel));
  blob = original;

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
