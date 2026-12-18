#include "TowerInclination.h"
#include "LoRaProtocol.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace imu;

Sample sample(unsigned n, float roll = 0, float pitch = 0, Vec3 gyro = {}, float vibration = 0) {
  Sample s;
  s.sequence = n;
  s.timeUs = int64_t(n) * config::kSampleIntervalUs;
  s.accelerationG = tilt::gravityVector({roll, pitch, NAN});
  s.accelerationG.z += vibration;
  s.gyroDps = gyro;
  s.temperatureC = 25;
  s.status = SampleStatus::Valid;
  return s;
}

void near(float measured, float expected, float tolerance = .001f) {
  assert(isfinite(measured) && fabsf(measured - expected) < tolerance);
}

void testOrderAndGaps() {
  nodeimu::TowerInclination pipeline;
  CalibrationData calibration;
  calibration.accel = {{.02f, -.01f, .015f}, {1.05f, .96f, 1}};
  calibration.gyroBiasDps = {.3f, -.2f, .1f};
  auto s = sample(1);
  s.accelerationG = {.02f, -.01f, 1.015f};
  const auto unconfirmed = pipeline.update(s, calibration);
  assert(!unconfirmed.valid && tilt::hasDirection(unconfirmed.standaloneGravity));
  pipeline.interrupt();
  calibration.gyroConfirmed = true;
  KalmanFilter kalman(config::kStandaloneGravityKalman);
  ComplementaryFilter fusion(config::kComplementaryAlpha);
  MovingAverageFilter x, y, z;
  for (unsigned i = 1; i <= 50; ++i) {
    auto reading = sample(i, i > 10 ? .50f : 0, i > 10 ? -.20f : 0, i == 11 ? Vec3{25,-10,0} : Vec3{});
    const auto expectedAcc = reading.accelerationG;
    const auto expectedGyro = reading.gyroDps;
    reading.accelerationG = {expectedAcc.x / 1.05f + .02f, expectedAcc.y / .96f - .01f,
                             expectedAcc.z + .015f};
    reading.gyroDps = {expectedGyro.x + .3f, expectedGyro.y - .2f, expectedGyro.z + .1f};
    const auto result = pipeline.update(reading, calibration);
    const auto stand = kalman.update(tilt::normalized(expectedAcc));
    const auto fused = fusion.update(stand, expectedGyro, i == 1 ? 0 : .02f);
    const auto expected = tilt::normalized({x.update(fused.x), y.update(fused.y), z.update(fused.z)});
    near(tilt::separation(stand, result.standaloneGravity), 0);
    assert(result.valid == (i >= config::kMovingAverageSize));
    if (result.valid) near(tilt::separation(result.gravity, expected), 0, .00005f);
  }
  auto lost = sample(51);
  lost.status = SampleStatus::I2cError;
  assert(!pipeline.update(lost, calibration).valid);
  assert(!pipeline.update(sample(52, 0, 0, {200, 0, 0}), calibration).valid);
  for (unsigned i = 80; i < 89; ++i) assert(!pipeline.update(sample(i, 20, 0), calibration).valid);
  assert(pipeline.update(sample(89, 20, 0), calibration).valid);
}

void testBaselineAndVibrationAlarm() {
  nodeimu::TowerInclination pipeline;
  CalibrationData calibration;
  calibration.gyroConfirmed = true;
  nodeimu::Inclination frame;
  unsigned i = 1;
  for (; i < 280; ++i) frame = pipeline.update(sample(i, .25f, -.10f), calibration);
  assert(frame.baselineSamples == config::kBaselineCaptureSamples);
  near(frame.relative.tilt, 0);
  near(frame.absolute.roll, .25f);
  bool vibrating = false;
  for (unsigned n = 0; n < 450; ++n) {
    frame = pipeline.update(sample(i++, 1.80f, -.10f, {}, n % 2 ? .066f : -.066f), calibration);
    vibrating |= frame.vibrating;
    assert(frame.valid);
  }
  assert(vibrating && frame.vibrating && frame.alarm);
  near(frame.relative.tilt, 1.55f, .02f);
  for (unsigned n = 0; n < 20; ++n) {
    frame = pipeline.update(sample(i++, 1.8f, 0, {}, .21f), calibration);
    assert(!frame.valid && frame.vibrating && frame.alarm);
    assert(frame.vibrationG > .18f);
  }
  pipeline.interrupt();
  for (unsigned n = 0; n < 150; ++n) frame = pipeline.update(sample(i++, .85f), calibration);
  assert(frame.alarm && frame.baselineSamples == config::kBaselineCaptureSamples);
  for (unsigned n = 0; n < 45; ++n) frame = pipeline.update(sample(i++, .1f), calibration);
  assert(frame.alarm);
  for (unsigned n = 0; n < 350; ++n) frame = pipeline.update(sample(i++, .1f), calibration);
  assert(!frame.alarm);
  near(frame.relative.roll, -.15f, .01f);
}

void testLegacyYawAndPackets() {
  nodeimu::TowerInclination pipeline;
  CalibrationData calibration;
  calibration.gyroConfirmed = true;
  nodeimu::Inclination frame;
  for (unsigned n = 1; n <= 15; ++n) frame = pipeline.update(sample(n, 0, 20), calibration);
  near(nodeimu::legacyPitch(frame), -20);
  near(frame.yawDegrees, 0);
  pipeline.interrupt();
  for (unsigned n = 1; n <= 115; ++n)
    frame = pipeline.update(sample(n, 0, 0, {0, 0, n > 15 ? 15.0f : 0.0f}), calibration);
  near(frame.yawDegrees, -30, .001f);
  near(frame.absolute.tilt, 0);
  using namespace TowerLoRaProtocol;
  DataPacket packet{};
  packet.validFlags = FLAG_BATTERY_VALID;
  setOrientation(packet, frame.absolute.roll, nodeimu::legacyPitch(frame), frame.yawDegrees);
  assert(packet.zCentidegrees == -3000 && (packet.validFlags & FLAG_Z_VALID) != 0);
  assert(packet.validFlags == (FLAG_X_VALID | FLAG_Y_VALID | FLAG_Z_VALID | FLAG_FAST_ORIENTATION |
                               FLAG_BATTERY_VALID));
  finalize(packet);
  assert(validate(packet) && sizeof(packet) == 23 && packet.version == 1);
  PacketParser parser;
  DataPacket decoded{};
  AckPacket ack{};
  ParseResult result = ParseResult::NONE;
  for (unsigned i = 0; i < sizeof(packet); ++i)
    result = parser.push(reinterpret_cast<const uint8_t*>(&packet)[i], decoded, ack);
  assert(result == ParseResult::DATA && decoded.zCentidegrees == -3000);
  setOrientation(packet, NAN, 90, NAN);
  assert(packet.yCentidegrees == 9000 && packet.zCentidegrees == 0);
  assert(packet.validFlags == (FLAG_Y_VALID | FLAG_FAST_ORIENTATION | FLAG_BATTERY_VALID));

  for (unsigned n = 116; n <= 122; ++n) {
    auto clipped = sample(n, 32, 0);
    clipped.status = SampleStatus::GyroSaturated;
    assert(!pipeline.update(clipped, calibration).valid);
  }
  for (unsigned n = 123; n <= 140; ++n) frame = pipeline.update(sample(n, 32, 0), calibration);
  assert(frame.valid);
  near(frame.yawDegrees, 0, .002f);
  assert(frame.absolute.roll > 25);

  pipeline.interrupt();
  for (unsigned n = 1; n <= 20; ++n) frame = pipeline.update(sample(n, 0, 90), calibration);
  assert(frame.valid && isnan(frame.absolute.roll) && isnan(frame.yawDegrees));
  near(frame.absolute.tilt, 90);
}
} // namespace

int main() {
  testOrderAndGaps();
  testBaselineAndVibrationAlarm();
  testLegacyYawAndPackets();
  std::puts("Node cascade, baseline, vibration, alarm persistence and v1 yaw passed");
}
