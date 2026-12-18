#include "InclinationPipeline/InclinationPipeline.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace imu;
using tilt::Mounting;
constexpr double kRad = 3.14159265358979323846 / 180.0;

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

Vec3 toSensor(FixtureAxes axes, Vec3 v) {
  return {axes.x.x * v.x + axes.y.x * v.y + axes.z.x * v.z,
          axes.x.y * v.x + axes.y.y * v.y + axes.z.y * v.z,
          axes.x.z * v.x + axes.y.z * v.y + axes.z.z * v.z};
}

void near(float a, float b, float tolerance = .0001f) {
  if (isnan(b)) assert(isnan(a));
  else assert(isfinite(a) && fabsf(a - b) <= tolerance);
}

void compare(Angles a, Angles b) {
  near(isfinite(b.roll) ? tilt::wrap180(a.roll - b.roll) : a.roll, isfinite(b.roll) ? 0 : NAN);
  near(a.pitch, b.pitch);
  near(a.tilt, b.tilt);
}

Vec3 accelReading(Vec3 ideal, const AccelCalibration& cal) {
  return {ideal.x / cal.scale.x + cal.offsetG.x, ideal.y / cal.scale.y + cal.offsetG.y,
          ideal.z / cal.scale.z + cal.offsetG.z};
}

Vec3 gyroReading(Vec3 ideal, Vec3 bias) { return {ideal.x + bias.x, ideal.y + bias.y, ideal.z + bias.z}; }

void checkTrajectory(Mounting mounting, FixtureAxes axes) {
  FilterSettings settings;
  settings.mounting = mounting;
  InclinationPipeline mounted(settings);
  settings.mounting = {};
  InclinationPipeline identity(settings);

  // Distinct per-sensor coefficients make an axis swap before calibration observable.
  CalibrationData sensor;
  sensor.accel = {{.012f, -.023f, .019f}, {.98f, 1.01f, 1.04f}};
  sensor.gyroBiasDps = {.61f, -.82f, .23f};
  sensor.accelConfirmed = sensor.gyroConfirmed = true;
  auto node = sensor;
  node.accel.offsetG = toNode(axes, sensor.accel.offsetG);
  const auto permuted = toNode(axes, sensor.accel.scale);
  node.accel.scale = {fabsf(permuted.x), fabsf(permuted.y), fabsf(permuted.z)};
  node.gyroBiasDps = toNode(axes, sensor.gyroBiasDps);

  unsigned seq = 0;
  InclinationFrame mountedFrame, identityFrame;
  const auto tick = [&](float roll, float pitch, float rollRate = 0, float pitchRate = 0) {
    const double r = roll * kRad, p = pitch * kRad;
    const Vec3 a{float(-sin(p)), float(sin(r) * cos(p)), float(cos(r) * cos(p))};
    const Vec3 w{rollRate, float(pitchRate * cos(r)), float(-pitchRate * sin(r))};
    Sample input;
    input.status = SampleStatus::Valid;
    input.sequence = ++seq;
    input.timeUs = int64_t(seq) * config::kSampleIntervalUs;
    input.temperatureC = 25;
    input.accelerationG = accelReading(toSensor(axes, a), sensor.accel);
    input.gyroDps = gyroReading(toSensor(axes, w), sensor.gyroBiasDps);
    mountedFrame = mounted.update(input, sensor);
    input.accelerationG = accelReading(a, node.accel);
    input.gyroDps = gyroReading(w, node.gyroBiasDps);
    identityFrame = identity.update(input, node);
    for (unsigned stage = 0; stage < StageCount; ++stage) {
      assert(mountedFrame.states[stage] == identityFrame.states[stage]);
      compare(mountedFrame.stages[stage], identityFrame.stages[stage]);
    }
    compare(mountedFrame.relative, identityFrame.relative);
  };

  for (unsigned n = 0; n < 24; ++n) tick(0, 0);
  near(mountedFrame.stages[Final].tilt, 0);
  assert(mounted.setBaseline(mountedFrame) && identity.setBaseline(identityFrame));
  for (unsigned n = 0; n < config::kBaselineCaptureSamples; ++n) tick(0, 0);
  assert(mounted.baseline().valid == kAllStages);
  near(mountedFrame.relative.tilt, 0);

  constexpr float targets[][2] = {{3, 0}, {-3, 0}, {0, 4}, {0, -4}, {3, -4}};
  float oldRoll = 0, oldPitch = 0;
  constexpr unsigned rampSamples = 50;
  for (const auto& target : targets) {
    const float dr = target[0] - oldRoll, dp = target[1] - oldPitch;
    for (unsigned n = 1; n <= rampSamples; ++n) {
      const float u = float(n) / rampSamples;
      tick(oldRoll + u * dr, oldPitch + u * dp,
           dr * config::kSampleRateHz / rampSamples, dp * config::kSampleRateHz / rampSamples);
    }
    for (unsigned n = 0; n < 300; ++n) tick(target[0], target[1]);
    const float spatial = float(acos(cos(target[0] * kRad) * cos(target[1] * kRad)) / kRad);
    near(mountedFrame.stages[Final].roll, target[0], .02f);
    near(mountedFrame.stages[Final].pitch, target[1], .02f);
    near(mountedFrame.stages[Final].tilt, spatial, .02f);
    near(mountedFrame.relative.tilt, spatial, .02f);
    oldRoll = target[0];
    oldPitch = target[1];
  }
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
        checkTrajectory(mounting, axes);
      }
    }
  }
  assert(valid == 24);
  InclinationPipeline pipeline;
  FilterSettings invalid;
  invalid.mounting = {-1, -2, -3};
  assert(!pipeline.configure(invalid));
  invalid.mounting = {1, 2, 4};
  assert(!pipeline.configure(invalid));
  std::puts("24 proper mappings, invalid rejection, seven-stage equivalence and signed inclinations passed");
}
