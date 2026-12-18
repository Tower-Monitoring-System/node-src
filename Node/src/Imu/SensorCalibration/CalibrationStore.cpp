#include "CalibrationStore.h"
#include <Preferences.h>
#include <stddef.h>
#include <string.h>

namespace imu {
namespace {

constexpr char kNamespace[] = "imu-cal", kKey[] = "coefficients", kTemperatureKey[] = "thermal";
constexpr uint32_t kDiagonalVersion = 1, kMatrixVersion = 2, kAccelFlag = 1, kGyroFlag = 2;

struct Coefficients {
  uint32_t version, flags;
  Vec3 offsetG, scale, gyroBiasDps;
  float gyroBiasTemperatureC;
};

struct DiagonalRecord {
  Coefficients data;
  uint32_t checksum;
};

struct MatrixRecord {
  Coefficients data;
  CrossAxisCorrection crossAxis;
  uint32_t checksum;
};

static_assert(sizeof(DiagonalRecord) == 52 && offsetof(DiagonalRecord, checksum) == 48,
              "Unexpected legacy NVS record layout");
static_assert(sizeof(MatrixRecord) == 76 && offsetof(MatrixRecord, checksum) == 72,
              "Unexpected matrix NVS record layout");

struct TemperatureRecord {
  uint32_t version, frame;
  TemperatureProfile profile;
  uint32_t checksum;
};
static_assert(sizeof(TemperatureRecord) == 48 && offsetof(TemperatureRecord, checksum) == 44,
              "Unexpected thermal NVS record layout");
constexpr uint32_t kTemperatureVersion = 1;

template <typename Record>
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

template <typename Record>
bool readRecord(Preferences& prefs, Record& record, uint32_t version) {
  return prefs.getBytes(kKey, &record, sizeof(record)) == sizeof(record) &&
         record.data.version == version && !(record.data.flags & ~(kAccelFlag | kGyroFlag)) &&
         record.checksum == crc(record);
}

template <typename Record>
bool saveRecord(Preferences& prefs, Record record, const char* key = kKey) {
  record.checksum = crc(record);
  Record previous{};
  if (prefs.getBytesLength(key) == sizeof(previous) &&
      prefs.getBytes(key, &previous, sizeof(previous)) == sizeof(previous) &&
      memcmp(&record, &previous, sizeof(record)) == 0) return true;
  return prefs.putBytes(key, &record, sizeof(record)) == sizeof(record);
}

} // namespace

bool readCalibration(CalibrationData& data) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) return false;

  Coefficients stored;
  CrossAxisCorrection crossAxis;
  const auto size = prefs.getBytesLength(kKey);
  if (size == sizeof(DiagonalRecord)) {
    DiagonalRecord record{};
    if (!readRecord(prefs, record, kDiagonalVersion)) return false;
    stored = record.data;
  } else if (size == sizeof(MatrixRecord)) {
    MatrixRecord record{};
    if (!readRecord(prefs, record, kMatrixVersion)) return false;
    stored = record.data;
    crossAxis = record.crossAxis;
  } else {
    return false;
  }

  const AccelCalibration accel{stored.offsetG, stored.scale, crossAxis};
  const bool accelConfirmed = stored.flags & kAccelFlag;
  if (accelConfirmed && !accel.valid()) return false;
  data = {accel, stored.gyroBiasDps, accelConfirmed, bool(stored.flags & kGyroFlag),
          stored.gyroBiasTemperatureC};
  return true;
}

bool writeCalibration(const CalibrationData& data) {
  if (data.accelConfirmed && !data.accel.valid()) return false;
  const bool matrix = data.accelConfirmed && !data.accel.crossAxis.empty();
  const Coefficients record{matrix ? kMatrixVersion : kDiagonalVersion,
                            (data.accelConfirmed ? kAccelFlag : 0u) | (data.gyroConfirmed ? kGyroFlag : 0u),
                            data.accel.offsetG, data.accel.scale, data.gyroBiasDps, data.gyroBiasTemperatureC};
  Preferences prefs;
  if (!prefs.begin(kNamespace)) return false;

  // One record per profile keeps coefficients and CRC in the same NVS write.
  if (matrix) return saveRecord(prefs, MatrixRecord{record, data.accel.crossAxis, 0});
  return saveRecord(prefs, DiagonalRecord{record, 0});
}

bool readTemperatureProfile(uint32_t frame, TemperatureProfile& profile) {
  Preferences prefs;
  TemperatureRecord record{};
  if (!prefs.begin(kNamespace, true) || prefs.getBytesLength(kTemperatureKey) != sizeof(record) ||
      prefs.getBytes(kTemperatureKey, &record, sizeof(record)) != sizeof(record) ||
      record.version != kTemperatureVersion || record.frame != frame ||
      record.checksum != crc(record) || !record.profile.valid()) return false;
  profile = record.profile;
  return true;
}

bool writeTemperatureProfile(uint32_t frame, const TemperatureProfile& profile) {
  Preferences prefs;
  return profile.valid() && prefs.begin(kNamespace) &&
         saveRecord(prefs, TemperatureRecord{kTemperatureVersion, frame, profile, 0}, kTemperatureKey);
}

bool clearTemperatureProfile() {
  Preferences prefs;
  return prefs.begin(kNamespace) && (!prefs.isKey(kTemperatureKey) || prefs.remove(kTemperatureKey));
}

} // namespace imu
