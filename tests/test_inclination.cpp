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

void verifyReferenceAndBaseline() {
  nodeimu::TowerInclination node;
  InclinationPipeline reference;
  CalibrationData cal;
  cal.accelConfirmed = cal.gyroConfirmed = true;
  nodeimu::Inclination measured;
  InclinationFrame expected;
  for (unsigned n = 1; n <= 20; ++n) {
    const auto packet = sample(n, 2, -1);
    measured = node.update(packet, cal);
    expected = reference.update(packet, cal, nodeimu::kProductionStage);
  }
  assert(node.startBaseline(400000) && reference.setBaseline(expected, nodeimu::kProductionStage));
  for (unsigned n = 21; n <= 280; ++n) {
    const auto packet = sample(n, 2, -1);
    measured = node.update(packet, cal);
    expected = reference.update(packet, cal, nodeimu::kProductionStage);
  }
  assert(!measured.baselineValid);
  Baseline fresh;
  assert(node.takeCompletedBaseline(fresh));
  assert(fresh.valid == kAllStages);
  node.setCommissionedBaseline(fresh);
  for (unsigned n = 281; n <= 600; ++n) {
    auto packet = sample(n, 2.5f, -1.3f, n == 281 ? Vec3{25, -15, 0} : Vec3{});
    if (n == 450) packet.status = SampleStatus::I2cError;
    measured = node.update(packet, cal);
    expected = reference.update(packet, cal, nodeimu::kProductionStage);
    assert(measured.valid == expected.usable(nodeimu::kProductionStage));
    if (measured.valid) {
      near(measured.absolute.tilt, expected.stages[nodeimu::kProductionStage].tilt, .000001f);
      near(measured.relative.tilt, expected.relative.tilt, .000001f);
    }
  }
  node.interrupt();
  measured = node.update(sample(601, 2.5f, -1.3f), cal);
  assert(measured.baselineValid);
}

void verifyAlarmAndYaw() {
  nodeimu::TowerInclination node;
  CalibrationData cal;
  cal.gyroConfirmed = true;
  nodeimu::Inclination measured;
  unsigned n = 1;
  for (; n < 250; ++n) {
    const auto i = n;
    measured = node.update(sample(n, 2.0f, 0, {}, i % 2 ? .066f : -.066f), cal);
    if (n < 101) assert(!measured.alarm);
  }
  assert(measured.valid && measured.vibrating && measured.alarm);
  for (unsigned i = 0; i < 20; ++i) {
    measured = node.update(sample(n++, 2.0f, 0, {}, .21f), cal);
    assert(!measured.valid && measured.vibrating && measured.alarm);
  }
  for (unsigned i = 0; i < 150; ++i) measured = node.update(sample(n++, .85f), cal);
  assert(measured.alarm);
  for (unsigned i = 0; i < 180; ++i) measured = node.update(sample(n++, .15f), cal);
  assert(!measured.alarm);

  node.interrupt();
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
  verifyReferenceAndBaseline();
  verifyAlarmAndYaw();
  std::puts("Reference filtering, commissioning, alarm hysteresis, singularities and v1 yaw passed");
}
