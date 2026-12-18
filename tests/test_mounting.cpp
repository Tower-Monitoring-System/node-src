#include "TiltCalculator/TiltCalculator.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace imu;
using tilt::Mounting;

struct FixtureAxes {
  Vec3 x, y, z;
};

Vec3 axis(int index) {
  const float s = index < 0 ? -1 : 1;
  const int a = index < 0 ? -index : index;
  return {a == 1 ? s : 0, a == 2 ? s : 0, a == 3 ? s : 0};
}

float dot(Vec3 a, Vec3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

Vec3 toNode(FixtureAxes axes, Vec3 v) { return {dot(axes.x, v), dot(axes.y, v), dot(axes.z, v)}; }

void near(float a, float b, float tolerance = .0001f) {
  if (isnan(b)) assert(isnan(a));
  else assert(isfinite(a) && fabsf(a - b) <= tolerance);
}

} // namespace

int main() {
  unsigned valid = 0;
  for (int8_t x = -3; x <= 3; ++x) {
    for (int8_t y = -3; y <= 3; ++y) {
      for (int8_t z = -3; z <= 3; ++z) {
        const Mounting mounting{x, y, z};
        const FixtureAxes axes{axis(x), axis(y), axis(z)};
        const float determinant = dot(cross(axes.x, axes.y), axes.z);
        assert(mounting.valid() == (determinant == 1));
        if (!mounting.valid()) continue;
        ++valid;
        const Vec3 vector{.3f, -.7f, .5f};
        const auto mounted = mounting.apply(vector);
        const auto expected = toNode(axes, vector);
        near(mounted.x, expected.x);
        near(mounted.y, expected.y);
        near(mounted.z, expected.z);
        near(magnitude(mounted), magnitude(vector));
        const auto vertical = mounting.apply(mounting.verticalInSensorFrame());
        near(vertical.x, 0);
        near(vertical.y, 0);
        near(vertical.z, 1);
      }
    }
  }
  assert(valid == 24);
  std::puts("Exactly 24 right-handed mappings and their signed axes passed");
}
