#include "BaselineStore.h"
#include <Preferences.h>
#include <stddef.h>
#include <type_traits>

namespace nodeimu {
namespace {
constexpr char kNamespace[] = "tower-imu", kBaselineKey[] = "baseline", kRevisionKey[] = "acc-rev";
constexpr uint32_t kVersion = 1;

struct Revision {
  uint32_t number, inverse;
};

struct Record {
  uint32_t version, revision, mask, source;
  int32_t mounting[3];
  uint32_t sampleUs, dlpf, window;
  float alpha, standaloneQ, standaloneR, hybridQ, hybridR;
  imu::AccelCalibration accel;
  imu::Vec3 gravity[imu::StageCount];
  uint32_t checksum;
};
static_assert(std::is_trivially_copyable<Record>::value && sizeof(Record) == 172 &&
              offsetof(Record, checksum) == 168, "Unexpected baseline record layout");

uint32_t checksum(const Record& record) {
  const auto* bytes = reinterpret_cast<const uint8_t*>(&record);
  uint32_t crc = 0xffffffffu;
  for (size_t i = 0; i < offsetof(Record, checksum); ++i) {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
  }
  return ~crc;
}

uint32_t readRevision(Preferences& prefs) {
  Revision revision{};
  if (prefs.getBytesLength(kRevisionKey) != sizeof(revision) ||
      prefs.getBytes(kRevisionKey, &revision, sizeof(revision)) != sizeof(revision) ||
      revision.inverse != ~revision.number) return 0;
  return revision.number;
}

bool writeRevision(Preferences& prefs, uint32_t number) {
  const Revision revision{number, ~number};
  return prefs.putBytes(kRevisionKey, &revision, sizeof(revision)) == sizeof(revision);
}

bool initializeRevision(Preferences& prefs) {
  // An untrusted epoch cannot be reused while an older record could still match it.
  if (prefs.isKey(kBaselineKey) && !prefs.remove(kBaselineKey)) return false;
  return writeRevision(prefs, 1);
}

bool consistent(const Record& r) {
  return r.mounting[0] == config::kMountingX && r.mounting[1] == config::kMountingY &&
         r.mounting[2] == config::kMountingZ && r.sampleUs == config::kSampleIntervalUs &&
         r.dlpf == config::kDlpf && r.window == config::kMovingAverageSize &&
         r.alpha == config::kComplementaryAlpha && r.standaloneQ == config::kStandaloneGravityKalman.q &&
         r.standaloneR == config::kStandaloneGravityKalman.r && r.hybridQ == config::kHybridGravityKalman.q &&
         r.hybridR == config::kHybridGravityKalman.r;
}

bool restore(const Record& r, imu::Baseline& baseline) {
  if (r.source >= imu::StageCount || (r.mask & ~uint32_t(imu::kAllStages)) ||
      !(r.mask & imu::stageBit(static_cast<imu::Stage>(r.source)))) return false;
  imu::Baseline candidate;
  candidate.source = static_cast<imu::Stage>(r.source);
  candidate.valid = static_cast<imu::StageMask>(r.mask);
  for (unsigned i = 0; i < imu::StageCount; ++i) {
    if (!candidate.has(static_cast<imu::Stage>(i))) continue;
    const float norm = imu::magnitude(r.gravity[i]);
    if (!isfinite(norm) || fabsf(norm - 1) > 1e-4f) return false;
    candidate.gravity[i] = r.gravity[i];
    candidate.angles[i] = imu::tilt::fromGravity(r.gravity[i]);
  }
  baseline = candidate;
  return true;
}
} // namespace

bool sameAccelerometer(const imu::AccelCalibration& a, const imu::AccelCalibration& b) {
  return a.offsetG.x == b.offsetG.x && a.offsetG.y == b.offsetG.y && a.offsetG.z == b.offsetG.z &&
         a.scale.x == b.scale.x && a.scale.y == b.scale.y && a.scale.z == b.scale.z;
}

bool readBaseline(const imu::CalibrationData& calibration, imu::Baseline& baseline) {
  if (!calibration.accelConfirmed || !calibration.accel.valid()) return false;
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) return false;
  const uint32_t revision = readRevision(prefs);
  Record record{};
  if (!revision || prefs.getBytesLength(kBaselineKey) != sizeof(record) ||
      prefs.getBytes(kBaselineKey, &record, sizeof(record)) != sizeof(record) ||
      record.version != kVersion || record.revision != revision || record.checksum != checksum(record) ||
      !consistent(record) || !sameAccelerometer(calibration.accel, record.accel)) return false;
  return restore(record, baseline);
}

bool writeBaseline(const imu::CalibrationData& calibration, const imu::Baseline& baseline) {
  if (!calibration.accelConfirmed || !calibration.accel.valid() || baseline.accelFallback) return false;
  Record record{kVersion, 0, baseline.valid, baseline.source,
                {config::kMountingX, config::kMountingY, config::kMountingZ},
                config::kSampleIntervalUs, config::kDlpf, config::kMovingAverageSize,
                config::kComplementaryAlpha, config::kStandaloneGravityKalman.q, config::kStandaloneGravityKalman.r,
                config::kHybridGravityKalman.q, config::kHybridGravityKalman.r, calibration.accel, {}, 0};
  for (unsigned i = 0; i < imu::StageCount; ++i)
    if (baseline.has(static_cast<imu::Stage>(i))) record.gravity[i] = baseline.gravity[i];
  imu::Baseline checked;
  if (!restore(record, checked)) return false;
  Preferences prefs;
  if (!prefs.begin(kNamespace)) return false;
  record.revision = readRevision(prefs);
  if (!record.revision) {
    if (!initializeRevision(prefs)) return false;
    record.revision = 1;
  }
  record.checksum = checksum(record);
  return prefs.putBytes(kBaselineKey, &record, sizeof(record)) == sizeof(record);
}

bool advanceCalibrationRevision() {
  Preferences prefs;
  if (!prefs.begin(kNamespace)) return false;
  const uint32_t previous = readRevision(prefs);
  if (!previous || previous == UINT32_MAX) return initializeRevision(prefs);
  return writeRevision(prefs, previous + 1);
}
} // namespace nodeimu
