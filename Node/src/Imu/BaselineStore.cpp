#include "BaselineStore.h"
#include <Preferences.h>
#include <stddef.h>
#include <string.h>

namespace nodeimu {
namespace {
constexpr char kNamespace[] = "node-baseline", kKey[] = "pose";
constexpr uint32_t kLegacyVersion = 1, kVersion = 2, kConfirmed = 1;

struct Record {
  uint32_t version, confirmed;
  BaselineRecord pose;
  uint32_t checksum;
};
static_assert(sizeof(Record) == 32 && offsetof(Record, checksum) == 28, "Unexpected baseline layout");

uint32_t crc(const Record& record) {
  const auto* bytes = reinterpret_cast<const uint8_t*>(&record);
  uint32_t crc = 0xffffffffu;
  for (size_t i = 0; i < offsetof(Record, checksum); ++i) {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

bool validAngle(float angle) { return isfinite(angle) && fabsf(angle) <= 180.001f; }

bool valid(const BaselineRecord& pose) {
  return pose.samples && validAngle(pose.angles.roll) && validAngle(pose.angles.pitch) &&
         validAngle(pose.angles.tilt) && pose.angles.tilt >= 0;
}
} // namespace

uint32_t baselineFrame(const imu::CalibrationData& calibration) {
  // Manual gyro calibration does not redefine the gravity frame.
  const auto a = calibration.accelConfirmed ? calibration.accel : imu::AccelCalibration{};
  const auto& c = a.crossAxis;
  const float fields[] = {a.offsetG.x, a.offsetG.y, a.offsetG.z, a.scale.x, a.scale.y, a.scale.z,
                          c.xy, c.xz, c.yx, c.yz, c.zx, c.zy};
  uint32_t h = 2166136261u;
  const auto mix = [&h](uint32_t value) {
    for (unsigned i = 0; i < 4; ++i) { h = (h ^ (value & 255u)) * 16777619u; value >>= 8; }
  };
  mix(uint32_t(config::kMountingX));
  mix(uint32_t(config::kMountingY));
  mix(uint32_t(config::kMountingZ));
  for (float f : fields) {
    uint32_t bits = 0;
    if (f != 0) memcpy(&bits, &f, sizeof(bits));
    mix(bits);
  }
  return h;
}

bool readBaseline(BaselineRecord& result) {
  Preferences nvs;
  Record record{};
  if (!nvs.begin(kNamespace, true) || nvs.getBytesLength(kKey) != sizeof(record) ||
      nvs.getBytes(kKey, &record, sizeof(record)) != sizeof(record) ||
      record.confirmed != kConfirmed || crc(record) != record.checksum) return false;
  auto pose = record.pose;
  if (record.version == kLegacyVersion && validAngle(pose.angles.roll) &&
      validAngle(pose.angles.pitch) && validAngle(pose.angles.tilt)) {
    // Legacy pitch folds past 90 degrees when inverted. The pitch magnitude
    // and roll recover the gravity direction's inclination without the old Z.
    const float legacyPitchMagnitude = fabsf(pose.angles.pitch);
    const float pitch = legacyPitchMagnitude > 90.0f ? 180.0f - legacyPitchMagnitude : legacyPitchMagnitude;
    const auto gravity = imu::tilt::gravityVector({pose.angles.roll, pitch, NAN});
    pose.angles.tilt = imu::tilt::fromGravity(gravity).tilt;
  } else if (record.version != kVersion) {
    return false;
  }
  if (!valid(pose)) return false;
  result = pose;
  return true;
}

bool writeBaseline(const BaselineRecord& pose) {
  if (!valid(pose)) return false;
  Preferences nvs;
  if (!nvs.begin(kNamespace)) return false;
  Record record{kVersion, kConfirmed, pose, 0};
  record.checksum = crc(record);
  return nvs.putBytes(kKey, &record, sizeof(record)) == sizeof(record);
}

bool clearBaseline() {
  Preferences nvs;
  return nvs.begin(kNamespace) && (!nvs.isKey(kKey) || nvs.remove(kKey));
}
} // namespace nodeimu
