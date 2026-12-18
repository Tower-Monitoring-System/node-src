#include "TiltCalculator.h"

namespace imu {
namespace tilt {
namespace {
constexpr float kDegreesPerRadian = 57.29577951308232f;
constexpr float kMinDirectionLength = 1e-6f;
constexpr float kRollMinProjection = 1e-4f;

Vec3 scale(Vec3 v, float k) {
  return {v.x * k, v.y * k, v.z * k};
}
Vec3 cross(Vec3 a, Vec3 b) {
  return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
} // namespace

Vec3 normalized(Vec3 v) {
  const float norm = magnitude(v);
  return isfinite(norm) && norm >= kMinDirectionLength ? scale(v, 1.0f / norm) : Vec3{};
}

Vec3 Mounting::apply(Vec3 sensor) const {
  const float values[] = {sensor.x, sensor.y, sensor.z};
  const auto axis = [&values](int index) {
    if (!index || index > 3 || index < -3) return float(NAN);
    return index > 0 ? values[index - 1] : -values[-index - 1];
  };
  return {axis(x), axis(y), axis(z)};
}

Vec3 Mounting::verticalInSensorFrame() const {
  if (!valid()) return {NAN, NAN, NAN};
  float values[3]{};
  if (z > 0) values[z - 1] = 1;
  else values[-z - 1] = -1;
  return {values[0], values[1], values[2]};
}

Angles fromGravity(Vec3 g) {
  const float length = magnitude(g);
  if (!isfinite(length) || length < kMinDirectionLength) return {};
  const float yz = hypotf(g.y, g.z);
  return {yz > length * kRollMinProjection ? atan2f(g.y, g.z) * kDegreesPerRadian : NAN,
          atan2f(-g.x, yz) * kDegreesPerRadian,
          atan2f(hypotf(g.x, g.y), g.z) * kDegreesPerRadian};
}

Angles paperAxes(Vec3 g) {
  const Angles a = fromGravity(g);
  if (!isfinite(a.tilt)) return {};
  return {-a.pitch, atan2f(g.y, hypotf(g.x, g.z)) * kDegreesPerRadian, a.tilt};
}

Vec3 gravityVector(Angles angles) {
  if (fabsf(angles.pitch) == 90.0f) return {-copysignf(1.0f, angles.pitch), 0, 0};
  const float roll = angles.roll / kDegreesPerRadian;
  const float pitch = angles.pitch / kDegreesPerRadian;
  const float cosPitch = cosf(pitch);
  return {-sinf(pitch), sinf(roll) * cosPitch, cosf(roll) * cosPitch};
}

Vec3 rotateGravity(Vec3 gravity, Vec3 bodyRateDps, float seconds) {
  const float speed = magnitude(bodyRateDps);
  if (seconds == 0 || speed == 0) return gravity;
  const float halfAngle = -0.5f * seconds * speed / kDegreesPerRadian;
  // Body coordinates rotate opposite the gyroscope's rotation in space.
  const Vec3 q = scale(bodyRateDps, sinf(halfAngle) / speed);
  const Vec3 t = scale(cross(q, gravity), 2.0f);
  const Vec3 delta = cross(q, t);
  const float w = cosf(halfAngle);
  return normalized({gravity.x + w * t.x + delta.x, gravity.y + w * t.y + delta.y,
                     gravity.z + w * t.z + delta.z});
}

Vec3 blendDirections(Vec3 from, Vec3 to, float weight) {
  if (weight == 0) return from;
  if (weight == 1) return to;
  const float dot = from.x * to.x + from.y * to.y + from.z * to.z;
  if (dot > 0.999f) {
    // The normalized chord approximates the great-circle arc for small innovations.
    return normalized({from.x + weight * (to.x - from.x), from.y + weight * (to.y - from.y),
                       from.z + weight * (to.z - from.z)});
  }
  Vec3 normal = cross(from, to);
  const float sine = magnitude(normal);
  // Antipodes have no unique great circle. Choose a perpendicular axis to avoid locking in place.
  if (sine < kMinDirectionLength)
    normal = cross(from, fabsf(from.x) < 0.9f ? Vec3{1, 0, 0} : Vec3{0, 1, 0});
  const Vec3 tangent = cross(normalized(normal), from);
  const float angle = weight * atan2f(sine, dot);
  const float c = cosf(angle), s = sinf(angle);
  return normalized({c * from.x + s * tangent.x, c * from.y + s * tangent.y,
                     c * from.z + s * tangent.z});
}

Angles fromAxes(float roll, float pitch) {
  const Vec3 g = gravityVector({roll, pitch, NAN});
  return {roll, pitch, atan2f(hypotf(g.x, g.y), g.z) * kDegreesPerRadian};
}

float separation(Vec3 reference, Vec3 measured) {
  if (!finite(reference) || !finite(measured) ||
      magnitude(reference) < kMinDirectionLength || magnitude(measured) < kMinDirectionLength) return NAN;
  const double ax = reference.x, ay = reference.y, az = reference.z;
  const double bx = measured.x, by = measured.y, bz = measured.z;
  const double x = ay * bz - az * by, y = az * bx - ax * bz, z = ax * by - ay * bx;
  return static_cast<float>(atan2(sqrt(x*x + y*y + z*z), ax*bx + ay*by + az*bz) *
                            kDegreesPerRadian);
}

float wrap180(float degrees) {
  return isfinite(degrees) ? remainderf(degrees, 360.0f) : NAN;
}

} // namespace tilt
} // namespace imu
