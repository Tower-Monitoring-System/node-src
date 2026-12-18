#include "BaselineStore.h"
#include "MpuSampler.h"
#include "SensorCalibration/CalibrationStore.h"
#include <Preferences.h>
#include <cassert>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace nodeimu;
using imu::SampleStatus;

namespace {
struct Fixture {
  BaselineCapture capture{BaselineSettings{200000, 600000, 3}};
  imu::CalibrationData cal;
  imu::Sample sample;
  Inclination angle;
  int64_t now = 0;
  bool enabled = true, connected = true, calibrating = false;
  Fixture() {
    cal.gyroConfirmed = true;
    angle.absolute = {179.99f, -3, NAN};
    angle.gravity = imu::tilt::gravityVector(angle.absolute);
    angle.absolute = imu::tilt::fromGravity(angle.gravity);
    angle.state = InclinationState::Ready;
    sample.status = SampleStatus::Valid;
    sample.temperatureC = 28;
    const auto g = angle.gravity;
    sample.accelerationG = {g.x, -g.y, -g.z};
  }
  void tick(bool advance = true, bool stale = false) {
    now += config::kSampleIntervalUs;
    if (advance) { ++sample.sequence; sample.timeUs = now; }
    capture.observe(sample, angle, cal, enabled, connected, calibrating, now + (stale ? 110000 : 0));
  }
  BaselineView view() const { return capture.view(baselineFrame(cal)); }
  void start() {
    assert(capture.start(now));
    tick(); tick();
    assert(view().state == BaselineState::WaitingStability);
  }
};

void testCaptureAndStore() {
  Fixture f;
  for (int i = 0; i < 4; ++i) f.tick();
  assert(f.view().state == BaselineState::Idle && !f.view().collected);
  assert(!f.capture.start(f.now, false));
  f.start();

  for (int i = 0; i < 10; ++i) {
    const float alternateRoll = i % 2 ? -179.99f : 179.99f;
    f.angle.gravity = imu::tilt::gravityVector({alternateRoll, -3, NAN});
    f.angle.absolute = imu::tilt::fromGravity(f.angle.gravity);
    f.tick();
  }
  assert(f.view().state == BaselineState::Validating && f.view().collected == 10);
  assert(mock::nvsWrites == 0);
  BaselineRecord record;
  const auto frame = baselineFrame(f.cal);
  assert(f.capture.takeWrite(frame, record) && !f.capture.takeWrite(frame, record));
  assert(f.view().state == BaselineState::Saving && !f.view().confirmed);
  assert(fabsf(fabsf(record.angles.roll) - 180) < .002f);
  assert(fabsf(record.angles.pitch - 177) < .002f);
  assert(fabsf(record.angles.tilt - 177) < .002f);
  assert(writeBaseline(record));
  f.capture.finishWrite(true);
  assert(f.view().state == BaselineState::Complete && f.view().confirmed);
  assert(mock::nvsWrites == 1 && f.view().saved.samples == 10);
  auto& stored = mock::nvs.at("node-baseline/pose");
  const auto current = stored;
  assert(stored.size() == 44 && stored[0] == 3);
  assert(record.temperatureC == 28 && record.minTemperatureC == 28 && record.maxTemperatureC == 28);
  stored.resize(32);
  stored[0] = 1;
  const float oldAzimuth = -45.0f;
  memcpy(stored.data() + 16, &oldAzimuth, sizeof(oldAzimuth));
  uint32_t crc = 0xffffffffu;
  for (size_t i = 0; i < stored.size() - sizeof(crc); ++i) {
    crc ^= stored[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
  }
  crc = ~crc;
  memcpy(stored.data() + 28, &crc, sizeof(crc));
  BaselineRecord migrated;
  assert(readBaseline(migrated) && migrated.samples == record.samples && migrated.frame == frame);
  assert(migrated.angles.roll == record.angles.roll && migrated.angles.pitch == record.angles.pitch);
  assert(fabsf(migrated.angles.tilt - 177) < .002f && mock::nvsWrites == 1);
  assert(isnan(migrated.temperatureC));
  stored = current;

  Fixture boot;
  BaselineRecord recovered;
  assert(readBaseline(recovered));
  boot.capture.restore(recovered);
  assert(boot.view().confirmed && boot.view().saved.angles.roll == record.angles.roll);
  assert(boot.view().saved.temperatureC == 28);
  boot.cal.gyroBiasDps.z = .32f;
  assert(boot.view().confirmed);
  boot.cal.accelConfirmed = true;
  boot.cal.accel.offsetG.x = .01f;
  assert(!boot.view().confirmed && boot.view().saved.samples == record.samples);

  f.start();
  for (int i = 0; i < 10; ++i) f.tick();
  assert(f.capture.takeWrite(frame, record));
  mock::failWrite = true;
  assert(!writeBaseline(record));
  f.capture.finishWrite(false);
  mock::failWrite = false;
  assert(f.view().state == BaselineState::StorageError && f.view().confirmed);
  assert(f.view().saved.angles.tilt == recovered.angles.tilt && mock::nvsWrites == 1);
  mock::nvs.at("node-baseline/pose")[9] ^= 1;
  assert(!readBaseline(record));
}

void testStabilityWait() {
  Fixture f;
  for (int i = 0; i < 10; ++i) f.tick();
  assert(!f.view().active() && !f.view().collected);
  assert(f.capture.start(f.now));
  f.tick(); f.tick();

  f.sample.status = SampleStatus::NotReady;
  f.tick();
  f.tick(false);
  f.sample.status = SampleStatus::Valid;
  f.sample.gyroDps.x = .55f;
  f.tick();
  assert(f.view().state == BaselineState::WaitingStability && !f.view().collected);
  f.sample.gyroDps.x = 0;
  f.tick(); f.tick(); f.tick();
  assert(f.view().state == BaselineState::Collecting && f.view().collected == 1);
  f.sample.gyroDps.x = .55f;
  f.tick();
  assert(f.view().state == BaselineState::Motion && !f.view().collected);

  f.sample.gyroDps.x = 0;
  f.start();
  f.sample.status = SampleStatus::I2cError;
  for (int i = 0; i < 9; ++i) f.tick();
  f.sample.status = SampleStatus::Valid;
  f.tick(); f.tick();
  assert(f.view().state == BaselineState::WaitingStability && !f.view().collected);
  f.tick();
  assert(f.view().state == BaselineState::Collecting && f.view().collected == 1);
  f.capture.cancel();

  assert(f.capture.start(f.now));
  f.sample.gyroDps.x = 1.2f;
  for (int i = 0; i < 29; ++i) f.tick();
  assert(f.view().state == BaselineState::WaitingStability);
  f.tick();
  assert(f.view().state == BaselineState::Timeout && !f.view().collected);
}

void testRejection() {
  Fixture f;
  f.start(); f.tick(); f.tick(false);
  assert(f.view().collected == 1);
  f.sample.status = SampleStatus::I2cError;
  f.tick();
  assert(f.view().state == BaselineState::InvalidSample);
  f.sample.status = SampleStatus::Valid;
  f.start(); f.tick(); f.tick(true, true);
  assert(f.view().state == BaselineState::InvalidSample);
  f.start(); f.tick(); f.enabled = false; f.tick();
  assert(f.view().state == BaselineState::Cancelled);
  f.enabled = true;
  f.start(); f.tick(); f.capture.cancel();
  assert(f.view().state == BaselineState::Cancelled);
  f.start(); f.tick(); f.sample.gyroDps.z = 1; f.tick();
  assert(f.view().state == BaselineState::Motion);
  f.sample.gyroDps.z = 0;
  f.start(); f.tick(); f.connected = false; f.tick();
  assert(f.view().state == BaselineState::SensorUnavailable);
  f.connected = true;
  f.start(); f.now += 700000; f.tick();
  assert(f.view().state == BaselineState::Timeout);

  // ±0.012 g around the same unit direction passes the angle and instantaneous gyro limits.
  // The online raw dispersion test must detect it during collection.
  f.start(); f.tick();
  const auto raw = f.sample.accelerationG;
  for (int i = 0; i < 3; ++i) {
    const float factor = i % 2 ? 1.012f : .988f;
    f.sample.accelerationG = {raw.x*factor,raw.y*factor,raw.z*factor};
    f.tick();
  }
  assert(f.view().state == BaselineState::Motion);
}

void testSlowDriftAndInvalidTemperature() {
  Fixture f;
  f.start();
  f.tick();
  const auto initial = f.angle.absolute;
  for (int i = 1; i <= 9; ++i) {
    const auto g = imu::tilt::gravityVector({initial.roll - i*.025f, initial.pitch, NAN});
    f.sample.accelerationG = {g.x, -g.y, -g.z};
    f.angle.gravity = g;
    f.angle.absolute = imu::tilt::fromGravity(g);
    f.tick();
  }
  assert(f.view().state == BaselineState::Motion && !f.view().confirmed);
  f.start(); f.tick();
  f.sample.temperatureC = NAN;
  f.tick();
  assert(f.view().state == BaselineState::InvalidSample);
  f.sample.temperatureC = 28;
  f.start(); f.tick();
  ++f.sample.sequence;
  f.tick();
  assert(f.view().state == BaselineState::InvalidSample);
}

MpuSampler sampler(Wire, 0x68);
bool allowStorage = true;
float beforeRoll = 0, beforeTilt = 0;
void sampleSlot(unsigned n) {
  Snapshot s;
  sampler.snapshot(s);
  if (n == 20) {
    sampler.setMaintenance(true);
    assert(!s.gyroConfirmed && s.baseline.confirmed && !s.measurementsReady());
    assert(s.baseline.saved.angles.roll == 5 && !s.canStartBaseline());
    assert(sampler.requestMaintenance(MaintenanceCommand::Calibrate));
  } else if (n == 2030) {
    assert(s.measurementsReady() && s.baseline.saved.samples == 1234 && !s.canStartBaseline());
    assert(!sampler.requestMaintenance(MaintenanceCommand::Baseline));
    assert(sampler.requestMaintenance(MaintenanceCommand::Reset));
    mock::failWrite = true;
  } else if (n == 2035) {
    assert(s.reset == ResetState::Error && s.measurementsReady() && s.baseline.confirmed);
    mock::failWrite = false;
    Wire.respondingAddress = 0;
  } else if (n == 2050) {
    assert(!s.connected && !s.gyroConfirmed && s.baseline.confirmed);
    Wire.respondingAddress = 0x68;
  } else if (n == 2130) {
    assert(s.connected && s.inclination.valid() && !s.gyroConfirmed && s.baseline.confirmed);
    assert(s.canCalibrate && !s.canStartBaseline());
    assert(s.baseline.saved.angles.roll == 5 && s.baseline.saved.samples == 1234);
    assert(sampler.requestMaintenance(MaintenanceCommand::Reset));
  } else if (n == 2140) {
    assert(s.reset == ResetState::Cleared && !s.baseline.confirmed);
    assert(sampler.requestMaintenance(MaintenanceCommand::Calibrate));
  } else if (n == 4150) {
    assert(s.canStartBaseline() && s.gyroConfirmed && s.baseline.target == 1500);
    beforeRoll = s.inclination.absolute.roll;
    beforeTilt = s.inclination.absolute.tilt;
    assert(sampler.requestMaintenance(MaintenanceCommand::Baseline));
    allowStorage = false;
  } else if (n == 5740) {
    assert(s.baseline.state == BaselineState::Saving && !s.canCancel());
    assert(!sampler.requestMaintenance(MaintenanceCommand::Cancel));
  } else if (n == 6020) {
    assert(s.baseline.state == BaselineState::StorageError && s.gyroConfirmed && s.canStartBaseline());
    assert(sampler.requestMaintenance(MaintenanceCommand::Baseline));
    allowStorage = true;
  } else if (n == 7580) {
    assert(s.measurementsReady() && s.baseline.saved.samples == 1500);
    assert(fabsf(beforeRoll - s.inclination.absolute.roll) < .0001f);
    assert(fabsf(beforeTilt - s.inclination.absolute.tilt) < .0001f);
    assert(s.baseline.saved.angles.roll > 4 && s.baseline.saved.angles.roll < 6);
    assert(fabsf(s.imuTemperatureC - 36.53f) < .01f);
    assert(s.baseline.saved.temperatureC == s.imuTemperatureC);
    assert(!sampler.requestMaintenance(MaintenanceCommand::Baseline));
    assert(sampler.requestMaintenance(MaintenanceCommand::Reset));
  } else if (n == 7590) {
    assert(s.reset == ResetState::Cleared && !s.baseline.confirmed && !s.gyroConfirmed);
    throw mock::EndSimulation{};
  }
  assert(n < 7600);
  mock::nvsAllowed = true;
  if (allowStorage) sampler.serviceStorage();
  mock::nvsAllowed = false;
}

enum class Interruption { GyroCollection, BaselineCollection, BaselineQueued };

void testPowerInterruption(Interruption stop) {
  mock::nvs.clear();
  imu::CalibrationData saved;
  saved.gyroConfirmed = true;
  saved.gyroBiasTemperatureC = 30;
  assert(imu::writeCalibration(saved));
  if (stop == Interruption::GyroCollection)
    assert(writeBaseline({{5,0,5}, 1500, baselineFrame(saved)}));
  const auto savedPose = mock::nvs.count("node-baseline/pose")
      ? mock::nvs.at("node-baseline/pose") : std::vector<uint8_t>{};

  MpuSampler running(Wire, 0x68);
  mock::clockMs = mock::releases = 0;
  assert(running.begin(18, 19));
  running.setMaintenance(true);
  // Power loss drops objects and queues. NVS only preserves writes serviced by the main loop.
  static MpuSampler* interrupted;
  static Interruption stage;
  interrupted = &running;
  stage = stop;
  mock::onRelease = +[](unsigned n) {
    Snapshot s;
    interrupted->snapshot(s);
    if (n == 30) assert(interrupted->requestMaintenance(MaintenanceCommand::Calibrate));
    if (n == 500 && stage == Interruption::GyroCollection) {
      assert(s.calibrating && s.baseline.confirmed);
      throw mock::EndSimulation{};
    }
    if (n == 2060)
      assert(s.gyroConfirmed && interrupted->requestMaintenance(MaintenanceCommand::Baseline));
    if (s.baseline.state == BaselineState::Collecting && stage == Interruption::BaselineCollection)
      throw mock::EndSimulation{};
    if (s.baseline.state == BaselineState::Saving && stage == Interruption::BaselineQueued) {
      assert(!s.baseline.confirmed);
      throw mock::EndSimulation{};
    }
    assert(n < 3700);
    interrupted->serviceStorage();
  };
  try { mock::samplingTask(mock::context); assert(false); }
  catch (const mock::EndSimulation&) {}

  MpuSampler restored(Wire, 0x68);
  mock::clockMs = mock::releases = 0;
  assert(restored.begin(18, 19));
  mock::onRelease = +[](unsigned n) { if (n == 30) throw mock::EndSimulation{}; };
  try { mock::samplingTask(mock::context); assert(false); }
  catch (const mock::EndSimulation&) {}
  Snapshot after;
  assert(restored.snapshot(after) && after.connected && after.inclination.valid());
  assert(!after.gyroConfirmed && !after.calibrating);
  assert(after.baseline.confirmed == !savedPose.empty() && !after.baseline.active());
  assert(fabsf(after.inclination.absolute.roll - 5) < .05f);
  if (savedPose.empty()) assert(!mock::nvs.count("node-baseline/pose"));
  else {
    assert(mock::nvs.at("node-baseline/pose") == savedPose);
    imu::CalibrationData gyro;
    assert(imu::readCalibration(gyro) && gyro.gyroBiasTemperatureC == 30);
  }
}

void testSampler() {
  mock::nvs.clear();
  mock::clockMs = mock::releases = 0;
  Wire.respondingAddress = 0x68; Wire.registers[0x75] = 0x68; Wire.registers[0x3a] = 1;
  const int16_t y = -1428, z = -16322;
  Wire.registers[0x3d] = uint16_t(y) >> 8; Wire.registers[0x3e] = uint16_t(y) & 255;
  Wire.registers[0x3f] = uint16_t(z) >> 8; Wire.registers[0x40] = uint16_t(z) & 255;
  imu::CalibrationData oldCalibration;
  oldCalibration.accelConfirmed = true;
  oldCalibration.gyroConfirmed = true;
  oldCalibration.gyroBiasTemperatureC = 36;
  assert(imu::writeCalibration(oldCalibration));
  assert(writeBaseline({{5,0,5}, 1234, baselineFrame(oldCalibration)}));
  assert(sampler.begin(18, 19));
  mock::onRelease = sampleSlot;
  try { mock::samplingTask(mock::context); assert(false); }
  catch (const mock::EndSimulation&) { mock::nvsAllowed = true; }
  BaselineRecord stored;
  assert(!readBaseline(stored));
  imu::CalibrationData storedCalibration;
  assert(imu::readCalibration(storedCalibration) && storedCalibration.accelConfirmed && !storedCalibration.gyroConfirmed);
  assert(!sampler.requestMaintenance(MaintenanceCommand::Baseline));
}
} // namespace

int main() {
  testCaptureAndStore();
  testStabilityWait();
  testRejection();
  testSlowDriftAndInvalidTemperature();
  testSampler();
  testPowerInterruption(Interruption::GyroCollection);
  testPowerInterruption(Interruption::BaselineCollection);
  testPowerInterruption(Interruption::BaselineQueued);
  std::puts("Baseline stability, NVS, abort/retry, power interruption and live angle recovery passed");
}
