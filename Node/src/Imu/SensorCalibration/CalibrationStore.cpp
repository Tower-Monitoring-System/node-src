#include "CalibrationStore.h"
#include <Preferences.h>
#include <stddef.h>

namespace imu {
namespace {

constexpr char kNamespace[] = "imu-cal", kKey[] = "coefficients";
constexpr uint32_t kVersion = 1, kAccelFlag = 1, kGyroFlag = 2;

struct Record {
  uint32_t version, flags;
  Vec3 offsetG, scale, gyroBiasDps;
  float gyroBiasTemperatureC;
  uint32_t checksum;
};

static_assert(sizeof(Record) == 52 && offsetof(Record, checksum) == 48,
              "Unexpected NVS record layout");

uint32_t crc(const Record& record) {
  const auto* bytes = reinterpret_cast<const uint8_t*>(&record);
  uint32_t value = 0xffffffffu;
  for (size_t i = 0; i < offsetof(Record, checksum); ++i) {
    value ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit) {
      value = (value >> 1) ^ (0xedb88320u & (0u - (value & 1u)));
    }
  }
  return ~value;
}

} // namespace

bool readCalibration(CalibrationData& data) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) return false;
  Record record{};
  if (prefs.getBytesLength(kKey) != sizeof(record) ||
      prefs.getBytes(kKey, &record, sizeof(record)) != sizeof(record) ||
      record.version != kVersion || record.flags & ~(kAccelFlag | kGyroFlag) ||
      record.checksum != crc(record)) return false;
  data = {{record.offsetG, record.scale}, record.gyroBiasDps,
          bool(record.flags & kAccelFlag), bool(record.flags & kGyroFlag), record.gyroBiasTemperatureC};
  return true;
}

bool writeCalibration(const CalibrationData& data) {
  Record record{kVersion, (data.accelConfirmed ? kAccelFlag : 0u) |
                               (data.gyroConfirmed ? kGyroFlag : 0u),
                data.accel.offsetG, data.accel.scale, data.gyroBiasDps, data.gyroBiasTemperatureC, 0};
  record.checksum = crc(record);
  Preferences prefs;
  if (!prefs.begin(kNamespace)) return false;
  Record previous{};
  if (prefs.getBytesLength(kKey) == sizeof(previous) &&
      prefs.getBytes(kKey, &previous, sizeof(previous)) == sizeof(previous) &&
      previous.checksum == record.checksum && crc(previous) == record.checksum) return true;
  return prefs.putBytes(kKey, &record, sizeof(record)) == sizeof(record);
}

} // namespace imu
