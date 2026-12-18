#include "TowerInclination.h"
#include "LoRaProtocol.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace imu;
using nodeimu::InclinationState;

Vec3 toSensor(Vec3 node) {
  constexpr int8_t axes[] = {config::kMountingX, config::kMountingY, config::kMountingZ};
  const float components[] = {node.x, node.y, node.z};
  float sensor[3]{};
  for (unsigned i = 0; i < 3; ++i) {
    const int axis = axes[i];
    sensor[(axis < 0 ? -axis : axis) - 1] = axis < 0 ? -components[i] : components[i];
  }
  return {sensor[0], sensor[1], sensor[2]};
}

Sample sample(unsigned n, float roll = 0, float pitch = 0, Vec3 gyro = {}, float vibration = 0) {
  Sample s;
  s.sequence = n;
  s.timeUs = int64_t(n) * config::kSampleIntervalUs;
  s.accelerationG = tilt::gravityVector({roll, pitch, NAN});
  s.accelerationG.z += vibration;
  s.accelerationG = toSensor(s.accelerationG);
  s.gyroDps = toSensor(gyro);
  s.temperatureC = 25;
  s.status = SampleStatus::Valid;
  return s;
}

void near(float measured, float expected, float tolerance = .001f) {
  assert(isfinite(measured) && fabsf(measured - expected) < tolerance);
}

void verifyKalmanThenAverage() {
  nodeimu::TowerInclination node;
  KalmanFilter reference(config::gravityNoiseFromDegrees(.001f, .03f));
  CalibrationData cal;
  config::KalmanParameters noise = config::kStandaloneGravityKalman;
  const auto expectedNoise = config::gravityNoiseFromDegrees(.001f, .03f);
  assert(noise.q == expectedNoise.q && noise.r == expectedNoise.r);
  constexpr unsigned window = 10;
  Vec3 history[window]{};
  cal.accel = {{.012f, -.023f, .019f}, {.98f, 1.01f, 1.04f}};
  cal.accelConfirmed = true;
  for (unsigned n = 1; n <= 240; ++n) {
    const float roll = n < 121 ? 180.25f : 179.75f;
    const float pitch = n < 121 ? 2.0f : -3.0f;
    auto input = sample(n, roll, pitch);
    const auto a = input.accelerationG;
    input.accelerationG = {a.x / cal.accel.scale.x + cal.accel.offsetG.x,
                           a.y / cal.accel.scale.y + cal.accel.offsetG.y,
                           a.z / cal.accel.scale.z + cal.accel.offsetG.z};
    const auto measured = node.update(input, cal);
    const auto direction = tilt::normalized(tilt::gravityVector({roll, pitch, NAN}));
    history[(n - 1) % window] = reference.update(direction);
    if (n < window) {
      assert(!measured.valid() && measured.state == InclinationState::WarmingUp);
      assert(isnan(measured.absolute.roll) && isnan(measured.absolute.tilt));
      continue;
    }
    Vec3 sum{};
    for (const auto& v : history) {
      sum.x += v.x;
      sum.y += v.y;
      sum.z += v.z;
    }
    const auto expected = tilt::fromGravity(tilt::normalized(sum));
    assert(measured.valid());
    near(magnitude(measured.gravity), 1);
    near(remainderf(measured.absolute.roll - expected.roll, 360), 0, .0001f);
    near(measured.absolute.pitch, expected.pitch, .0001f);
    near(measured.absolute.tilt, expected.tilt, .0001f);
    assert(fabsf(measured.absolute.roll) > 179.5f);
  }
}

void verifyComplementary() {
  nodeimu::TowerInclination fused(true), standalone(false);
  CalibrationData cal;
  cal.gyroConfirmed = true;
  cal.gyroBiasDps = {.6f, -.4f, .2f};
  KalmanFilter reference(config::kStandaloneGravityKalman);
  MovingAverageFilter mean;
  int64_t timeUs = 0;
  float roll = 0;
  constexpr float kRadians = .01745329252f;
  constexpr float kRateDps = 8;
  for (unsigned n = 1; n <= 25; ++n) {
    const auto elapsed = n % 2 ? 13000 : 27000;
    timeUs += elapsed;
    auto input = sample(n, 0, 0, {kRateDps, 0, 0});
    input.timeUs = timeUs;
    input.gyroDps.x += cal.gyroBiasDps.x;
    input.gyroDps.y += cal.gyroBiasDps.y;
    input.gyroDps.z += cal.gyroBiasDps.z;
    if (n > 1) {
      const float predicted = (roll + kRateDps * elapsed * 1e-6f) * kRadians;
      roll = atan2f(config::kComplementaryAlpha * sinf(predicted),
                    config::kComplementaryAlpha * cosf(predicted) + 1 - config::kComplementaryAlpha) / kRadians;
    }
    const auto expected = tilt::fromGravity(mean.update(reference.update(
        tilt::gravityVector({roll, 0, NAN}), elapsed / static_cast<float>(config::kSampleIntervalUs))));
    const auto actual = fused.update(input, cal);
    const auto control = standalone.update(input, cal);
    if (mean.ready()) {
      near(actual.absolute.roll, expected.roll, .0001f);
      near(actual.absolute.tilt, expected.tilt, .0001f);
      near(control.absolute.roll, 0);
    }
  }

  fused.interrupt();
  auto compensated = [&](unsigned n, Vec3 rate) {
    auto input = sample(n, 0, 0, rate);
    input.gyroDps.x += cal.gyroBiasDps.x;
    input.gyroDps.y += cal.gyroBiasDps.y;
    input.gyroDps.z += cal.gyroBiasDps.z;
    return input;
  };
  for (unsigned n = 1; n <= 10; ++n) {
    const auto estimated = fused.update(compensated(n, {.2f, 0, 0}), cal);
    if (estimated.valid()) near(estimated.absolute.tilt, 0);
  }
  auto missing = compensated(11, {});
  missing.status = SampleStatus::I2cError;
  assert(!fused.update(missing, cal).valid());
  near(fused.update(compensated(12, {180, 0, 0}), cal).absolute.tilt, 0);
  auto saturated = compensated(13, {180, 0, 0});
  saturated.status = SampleStatus::GyroSaturated;
  near(fused.update(saturated, cal).absolute.tilt, 0);
  cal.gyroConfirmed = false;
  near(fused.update(compensated(14, {180, 0, 0}), cal).absolute.tilt, 0);
}

void verifyInvalidAndGaps() {
  nodeimu::TowerInclination node;
  CalibrationData cal;
  for (unsigned n = 1; n <= 10; ++n) node.update(sample(n, 2, -1), cal);
  auto duplicate = sample(10, 2, -1);
  duplicate.timeUs += 100;
  assert(node.update(duplicate, cal).state == InclinationState::Gap);
  for (unsigned n = 11; n <= 20; ++n)
    assert(node.update(sample(n, 2, -1), cal).valid() == (n == 20));

  for (unsigned n = 21; n <= 23; ++n) {
    auto i2c = sample(n);
    i2c.status = SampleStatus::I2cError;
    const auto missed = node.update(i2c, cal);
    assert(missed.state == InclinationState::SensorUnavailable && isnan(missed.absolute.roll));
  }
  const auto recovered = node.update(sample(24, 2.2f, -1), cal);
  assert(recovered.valid() && recovered.absolute.roll > 2.0f);
  assert(node.update(sample(26, 2.2f, -1), cal).valid());

  auto notReady = sample(27);
  notReady.status = SampleStatus::NotReady;
  assert(!node.update(notReady, cal).valid());
  assert(node.update(sample(28, 3, 4), cal).state == InclinationState::Gap);
  for (unsigned n = 29; n <= 37; ++n)
    assert(node.update(sample(n, 3, 4), cal).valid() == (n == 37));

  auto invalid = sample(38);
  invalid.accelerationG.y = INFINITY;
  assert(node.update(invalid, cal).state == InclinationState::InvalidAcceleration);
  assert(node.update(sample(39, 3, 4, {}, .21f), cal).state == InclinationState::Dynamic);
  auto saturated = sample(40);
  saturated.status = SampleStatus::Saturated;
  assert(node.update(saturated, cal).state == InclinationState::InvalidAcceleration);
  assert(node.update(sample(100, -3, 4), cal).state == InclinationState::Gap);
  for (unsigned n = 101; n < 109; ++n)
    assert(node.update(sample(n, -3, 4), cal).state == InclinationState::WarmingUp);
  auto accelOnly = sample(109, -3, 4);
  accelOnly.status = SampleStatus::GyroSaturated;
  const auto afterGap = node.update(accelOnly, cal);
  assert(afterGap.valid() && isfinite(afterGap.absolute.tilt));
  near(afterGap.absolute.roll, -3);
  near(afterGap.absolute.pitch, 4);
  near(nodeimu::legacyPitch(afterGap), -4);
  node.interrupt();
  assert(node.update(sample(1, 2, -1), cal).state == InclinationState::WarmingUp);
}

void verifySpatialTiltAndProtocol() {
  nodeimu::TowerInclination node;
  const CalibrationData cal; // Spatial tilt is available before gyro calibration.
  nodeimu::Inclination measured;
  for (unsigned n = 1; n <= 115; ++n) {
    measured = node.update(sample(n, 0, 0, {0, 0, 15}), cal);
    if (measured.valid()) near(measured.absolute.tilt, 0);
  }
  assert(measured.valid());

  node.interrupt();
  for (unsigned n = 1; n <= 20; ++n) measured = node.update(sample(n, 45, 45), cal);
  near(measured.absolute.tilt, 60);
  using namespace TowerLoRaProtocol;
  DataPacket packet{};
  packet.validFlags = FLAG_BATTERY_VALID;
  setOrientation(packet, measured.absolute.roll, nodeimu::legacyPitch(measured), measured.absolute.tilt);
  finalize(packet);
  assert(packet.xCentidegrees == 4500 && packet.yCentidegrees == -4500 && packet.zCentidegrees == 6000);
  assert((packet.validFlags & FLAG_Z_VALID) && validate(packet));
  assert(sizeof(packet) == 23 && sizeof(AckPacket) == 13 && packet.version == 1);
  PacketParser parser;
  DataPacket decoded{};
  AckPacket ack{};
  ParseResult result = ParseResult::NONE;
  for (unsigned i = 0; i < sizeof(packet); ++i)
    result = parser.push(reinterpret_cast<const uint8_t*>(&packet)[i], decoded, ack);
  assert(result == ParseResult::DATA && decoded.zCentidegrees == 6000);
  AckPacket reply{};
  reply.nodeId = 1;
  reply.messageId = 7;
  reply.status = ACK_ACCEPTED;
  finalize(reply);
  for (unsigned i = 0; i < sizeof(reply); ++i)
    result = parser.push(reinterpret_cast<const uint8_t*>(&reply)[i], decoded, ack);
  assert(result == ParseResult::ACK && validate(ack) && ack.nodeId == 1 && ack.messageId == 7);

  node.interrupt();
  for (unsigned n = 1; n <= 20; ++n) measured = node.update(sample(n, 0, 90), cal);
  assert(measured.valid() && isnan(measured.absolute.roll));
  near(measured.absolute.tilt, 90);
  setOrientation(packet, measured.absolute.roll, nodeimu::legacyPitch(measured), measured.absolute.tilt);
  assert(packet.yCentidegrees == -9000 && packet.zCentidegrees == 9000);
  assert((packet.validFlags & FLAG_Z_VALID) && !(packet.validFlags & FLAG_X_VALID));

  node.interrupt();
  for (unsigned n = 1; n <= 20; ++n) measured = node.update(sample(n, 180, 0), cal);
  near(measured.absolute.tilt, 180);
  setOrientation(packet, measured.absolute.roll, nodeimu::legacyPitch(measured), measured.absolute.tilt);
  assert(packet.zCentidegrees == 18000 && (packet.validFlags & FLAG_Z_VALID));

  setOrientation(packet, 0, 0, -1);
  assert(!(packet.validFlags & FLAG_Z_VALID));
}
} // namespace

int main() {
  verifyKalmanThenAverage();
  verifyComplementary();
  verifyInvalidAndGaps();
  verifySpatialTiltAndProtocol();
  std::puts("Complementary with measured dt, standalone, window recovery and LoRa v1 spatial tilt passed");
}
