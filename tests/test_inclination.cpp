#include "TowerInclination.h"
#include "LoRaProtocol.h"
#include <cassert>
#include <cstdio>

namespace {
using namespace imu;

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

void verifyReferenceAndLiveAngles() {
  nodeimu::TowerInclination node;
  InclinationPipeline reference;
  CalibrationData cal;
  cal.accelConfirmed = cal.gyroConfirmed = true;
  constexpr float poses[][2] = {{2, -1}, {2.05f, -1.03f}, {-3, 4}, {3, -4}};
  unsigned n = 0;
  for (const auto& pose : poses) {
    nodeimu::Inclination measured;
    for (unsigned slot = 0; slot < 180; ++slot) {
      auto input = sample(++n, pose[0], pose[1]);
      if (slot == 80) input.status = SampleStatus::I2cError;
      if (slot == 100) input = sample(n, pose[0], pose[1], {}, .21f);
      measured = node.update(input, cal);
      const auto expected = reference.update(input, cal, nodeimu::kProductionStage);
      assert(measured.state == expected.states[nodeimu::kProductionStage]);
      assert(measured.valid == expected.usable(nodeimu::kProductionStage));
      if (measured.valid) {
        const auto angles = expected.stages[nodeimu::kProductionStage];
        near(measured.absolute.roll, angles.roll, .000001f);
        near(measured.absolute.pitch, angles.pitch, .000001f);
        near(measured.absolute.tilt, angles.tilt, .000001f);
      } else {
        assert(isnan(measured.absolute.roll) && isnan(measured.absolute.pitch) && isnan(measured.absolute.tilt));
      }
    }
    near(measured.absolute.roll, pose[0], .005f);
    near(measured.absolute.pitch, pose[1], .005f);
    near(nodeimu::legacyPitch(measured), -pose[1], .005f);
  }
}

void verifyYawAndProtocol() {
  nodeimu::TowerInclination node;
  CalibrationData cal;
  cal.gyroConfirmed = true;
  nodeimu::Inclination measured;
  unsigned n;
  for (n = 1; n <= 115; ++n)
    measured = node.update(sample(n, 0, 0, {0, 0, n > 15 ? 15.0f : 0.0f}), cal);
  near(measured.yawDegrees, -30);
  near(measured.absolute.tilt, 0);
  using namespace TowerLoRaProtocol;
  DataPacket packet{};
  packet.validFlags = FLAG_BATTERY_VALID;
  setOrientation(packet, measured.absolute.roll, nodeimu::legacyPitch(measured), measured.yawDegrees);
  finalize(packet);
  assert(packet.zCentidegrees == -3000 && (packet.validFlags & FLAG_Z_VALID) != 0 && validate(packet));
  assert(sizeof(packet) == 23 && sizeof(AckPacket) == 13 && packet.version == 1);
  PacketParser parser;
  DataPacket decoded{};
  AckPacket ack{};
  ParseResult result = ParseResult::NONE;
  for (unsigned i = 0; i < sizeof(packet); ++i)
    result = parser.push(reinterpret_cast<const uint8_t*>(&packet)[i], decoded, ack);
  assert(result == ParseResult::DATA && decoded.zCentidegrees == -3000);

  node.interrupt();
  for (n = 1; n <= 20; ++n) measured = node.update(sample(n, 0, 90), cal);
  assert(measured.valid && isnan(measured.absolute.roll) && isnan(measured.yawDegrees));
  near(measured.absolute.tilt, 90);
  setOrientation(packet, measured.absolute.roll, nodeimu::legacyPitch(measured), measured.yawDegrees);
  assert(packet.yCentidegrees == -9000 && packet.zCentidegrees == 0 && !(packet.validFlags & FLAG_Z_VALID));
}
} // namespace

int main() {
  verifyReferenceAndLiveAngles();
  verifyYawAndProtocol();
  std::puts("Absolute reference filtering, signed inclination, singularities and LoRa v1 yaw passed");
}
