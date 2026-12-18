#include "BaselineStore.h"
#include <Preferences.h>
#include <stddef.h>
#include <string.h>

namespace nodeimu {
namespace {
constexpr char kNamespace[] = "node-baseline", kKey[] = "pose";
constexpr uint32_t kYawVersion = 1, kAnglesVersion = 2, kVersion = 3, kConfirmed = 1;

struct Header {
  uint32_t version, confirmed;
};
struct LegacyRecord {
  Header header;
  imu::Angles angles;
  uint32_t samples, frame, checksum;
};
struct Record {
  Header header;
  BaselineRecord pose;
  uint32_t checksum;
};
static_assert(sizeof(LegacyRecord) == 32 && offsetof(LegacyRecord, checksum) == 28, "Unexpected legacy baseline layout");
static_assert(sizeof(Record) == 44 && offsetof(Record, checksum) == 40, "Unexpected baseline layout");

template <typename T>
uint32_t crc(const T& record) {
  const auto* bytes = reinterpret_cast<const uint8_t*>(&record);
  uint32_t crc = 0xffffffffu;
  for (size_t i = 0; i < offsetof(T, checksum); ++i) {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

bool validAngle(float angle) { return isfinite(angle) && fabsf(angle) <= 180.001f; }

bool valid(const BaselineRecord& pose) {
  const bool temperatureValid = (isnan(pose.temperatureC) && isnan(pose.minTemperatureC) && isnan(pose.maxTemperatureC)) ||
      (isfinite(pose.minTemperatureC) && isfinite(pose.maxTemperatureC) &&
       pose.minTemperatureC <= pose.temperatureC && pose.temperatureC <= pose.maxTemperatureC);
  return temperatureValid && pose.samples && validAngle(pose.angles.roll) && validAngle(pose.angles.pitch) &&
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
  const auto mixFloat = [&mix](float value) {
    uint32_t bits = 0;
    if (value != 0) memcpy(&bits, &value, sizeof(bits));
    mix(bits);
  };
  for (float f : fields) mixFloat(f);
  const auto& t = calibration.thermal;
  if (t.accelGPerC.x != 0 || t.accelGPerC.y != 0 || t.accelGPerC.z != 0) {
    mix(0x54484552u); // An accelerometer thermal correction changes the gravity reference.
    const float offsets[] = {t.minC, t.referenceC, t.maxC, t.accelGPerC.x, t.accelGPerC.y, t.accelGPerC.z};
    for (float offset : offsets) mixFloat(offset);
  }
  return h;
}

bool readBaseline(BaselineRecord& result) {
  Preferences nvs;
  if (!nvs.begin(kNamespace, true)) return false;
  BaselineRecord pose;
  const auto size = nvs.getBytesLength(kKey);
  if (size == sizeof(Record)) {
    Record record{};
    if (nvs.getBytes(kKey, &record, sizeof(record)) != sizeof(record) ||
        record.header.version != kVersion || record.header.confirmed != kConfirmed ||
        crc(record) != record.checksum) return false;
    pose = record.pose;
  } else if (size == sizeof(LegacyRecord)) {
    LegacyRecord record{};
    if (nvs.getBytes(kKey, &record, sizeof(record)) != sizeof(record) ||
        record.header.confirmed != kConfirmed || crc(record) != record.checksum ||
        (record.header.version != kYawVersion && record.header.version != kAnglesVersion)) return false;
    pose = {record.angles, record.samples, record.frame};
    if (record.header.version == kYawVersion && validAngle(pose.angles.roll) &&
        validAngle(pose.angles.pitch) && validAngle(pose.angles.tilt)) {
      const float legacy = fabsf(pose.angles.pitch);
      const float pitch = legacy > 90.0f ? 180.0f - legacy : legacy;
      const auto gravity = imu::tilt::gravityVector({pose.angles.roll, pitch, NAN});
      pose.angles.tilt = imu::tilt::fromGravity(gravity).tilt;
    }
  } else {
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
  Record record{{kVersion, kConfirmed}, pose, 0};
  record.checksum = crc(record);
  return nvs.putBytes(kKey, &record, sizeof(record)) == sizeof(record);
}

bool clearBaseline() {
  Preferences nvs;
  return nvs.begin(kNamespace) && (!nvs.isKey(kKey) || nvs.remove(kKey));
}
} // namespace nodeimu
