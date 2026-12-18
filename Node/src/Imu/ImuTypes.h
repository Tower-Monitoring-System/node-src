#pragma once

#include <stdint.h>
#include <math.h>

namespace imu {

struct Vec3 {
  float x = 0, y = 0, z = 0;
};

struct Angles {
  float roll = NAN, pitch = NAN, tilt = NAN;
};

enum class SampleStatus : uint8_t { Offline, Starting, I2cError, NotReady, Saturated, Valid, GyroSaturated };

inline bool hasAcceleration(SampleStatus status) {
  return status == SampleStatus::Valid || status == SampleStatus::GyroSaturated;
}

struct Sample {
  int64_t timeUs = 0;
  uint32_t sequence = 0;
  SampleStatus status = SampleStatus::Offline;
  Vec3 accelerationG;
  Vec3 gyroDps;
  float temperatureC = NAN;
  int16_t counts[7]{}; // Ax, Ay, Az, temperature, Gx, Gy, Gz
};

inline bool finite(Vec3 v) {
  return isfinite(v.x) && isfinite(v.y) && isfinite(v.z);
}

inline float magnitude(Vec3 v) {
  return sqrtf(v.x * v.x + v.y * v.y + v.z * v.z);
}

} // namespace imu
