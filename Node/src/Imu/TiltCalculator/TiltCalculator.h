#pragma once
#include "../ImuTypes.h"

namespace imu {
namespace tilt {

struct Mounting {
  int8_t x = 1, y = 2, z = 3;
  constexpr bool valid() const {
    const int a = x < 0 ? -x : x, b = y < 0 ? -y : y, c = z < 0 ? -z : z;
    return a >= 1 && a <= 3 && b >= 1 && b <= 3 && c >= 1 && c <= 3 &&
           (a - b) * (b - c) * (c - a) * x * y * z > 0;
  }
  Vec3 apply(Vec3 sensor) const;
  Vec3 verticalInSensorFrame() const;
};

Angles fromGravity(Vec3 gravity);
Angles paperAxes(Vec3 gravity);
Angles fromAxes(float roll, float pitch);
Vec3 gravityVector(Angles angles);
Vec3 normalized(Vec3 v);
// The filter inputs are unit directions. Zero represents an unavailable direction.
inline bool hasDirection(Vec3 v) {
  const float norm2 = v.x * v.x + v.y * v.y + v.z * v.z;
  return norm2 > 0.5f && norm2 < 1.5f;
}
Vec3 blendDirections(Vec3 from, Vec3 to, float weight);
Vec3 rotateGravity(Vec3 gravity, Vec3 bodyRateDps, float seconds);
float separation(Vec3 reference, Vec3 measured);
float wrap180(float degrees);

} // namespace tilt
} // namespace imu
