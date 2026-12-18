#include "MpuSampler.h"
#include "SensorCalibration/CalibrationStore.h"
#include <Preferences.h>
#include <cassert>
#include <cstdio>

namespace {
nodeimu::MpuSampler node(Wire, 0x68), rebooted(Wire, 0x68);
nodeimu::MpuSampler* active = &node;

void setRoll(float roll) {
  const auto gravity = imu::tilt::gravityVector({roll, 0, NAN});
  const float components[] = {gravity.x, gravity.y, gravity.z};
  for (unsigned i = 0; i < 3; ++i) {
    const auto counts = static_cast<uint16_t>(static_cast<int16_t>(lroundf(components[i] * 16384)));
    Wire.registers[0x3b + i * 2] = counts >> 8;
    Wire.registers[0x3c + i * 2] = counts & 0xff;
  }
}

void release(unsigned n) {
  // Explicit service represents the Node loop. The task itself cannot enter NVS.
  mock::nvsAllowed = true;
  active->serviceStorage();
  mock::nvsAllowed = false;

  nodeimu::Snapshot frame;
  const bool fresh = active->snapshot(frame);
  if (active == &rebooted) {
    const imu::AccelCalibration measured{{0, .017f, 0}, {1, 1, 1}};
    if (n == 25) {
      assert(fresh && frame.connected && frame.accelConfirmed && !frame.gyroConfirmed);
      assert(frame.inclination.baselineValid && frame.inclination.valid);
      assert(fabsf(frame.inclination.relative.tilt - 2) < .02f);
      mock::failWrite = true;
      assert(active->requestAccelerometer(measured));
    }
    if (n == 29) {
      assert(frame.command == nodeimu::CommandState::StorageError && frame.inclination.baselineValid);
      mock::failWrite = false;
      assert(active->requestAccelerometer(measured));
    }
    if (n == 35) {
      assert(frame.command == nodeimu::CommandState::Saved && !frame.inclination.baselineValid);
      assert(frame.accelConfirmed && !frame.gyroConfirmed && frame.inclination.valid);
      assert(fabsf(frame.inclination.absolute.roll - 6) < .10f);
      assert(active->requestAccelerometer(measured));
    }
    if (n == 39) {
      assert(frame.command == nodeimu::CommandState::Unchanged);
      throw mock::EndSimulation{};
    }
    return;
  }
  if (n == 2) assert(fresh && frame.timeUs == 20000);
  nodeimu::MountReading mount;
  if (n == 20) {
    assert(fresh && frame.connected && frame.accelConfirmed && !frame.gyroConfirmed);
    assert(frame.inclination.valid && !frame.inclination.baselineValid && isnan(frame.inclination.yawDegrees));
    assert(!active->takeMountReading(mount));
    assert(active->requestMountReading() == 400000);
  }
  if (n == 21) {
    assert(active->takeMountReading(mount));
    assert(mount.sample.sequence == 20 && mount.sample.timeUs == frame.timeUs);
    assert(mount.sample.status == imu::SampleStatus::Valid && mount.calibration.accelConfirmed);
    assert(!mount.calibration.gyroConfirmed && !mount.baselineValid && isnan(mount.relative.tilt));
    assert(fabsf(mount.sample.accelerationG.y - sinf(5 * .017453293f)) < .0001f);
    assert(mount.absolute.tilt == frame.inclination.absolute.tilt);
    assert(!active->takeMountReading(mount));
  }
  if (n == 22) {
    Wire.registers[0x3a] = 0;
    active->requestMountReading();
  }
  if (n == 23) {
    Wire.registers[0x3a] = 1;
    assert(active->takeMountReading(mount) && mount.sample.status == imu::SampleStatus::NotReady);
    assert(isnan(mount.absolute.tilt));
  }
  if (n == 2300) {
    assert(frame.gyroConfirmed && !frame.inclination.baselineValid);
    assert(active->requestBaseline());
  }
  if (n == 2600) {
    assert(frame.inclination.baselineValid && frame.capture.accepted == config::kBaselineCaptureSamples);
    assert(frame.command == nodeimu::CommandState::Saved);
    setRoll(7);
  }
  if (n == 2820) {
    assert(fresh && frame.connected && frame.inclination.valid);
    assert(fabsf(frame.inclination.relative.tilt - 2) < .02f);
    assert(frame.timeUs == int64_t(n - 1) * 20000);
    mock::clockMs += 45;
  }
  if (n == 2821) assert(fresh && frame.skippedSlots == 2 && !frame.inclination.valid);
  if (n == 2840) Wire.available = false;
  if (n == 2844) {
    assert(fresh && !frame.connected && !frame.inclination.valid && frame.inclination.baselineValid);
    Wire.available = true;
  }
  if (n == 2939) active->requestMountReading();
  if (n == 2940) {
    assert(fresh && frame.connected && frame.inclination.valid && !frame.gyroConfirmed);
    assert(fabsf(frame.inclination.relative.tilt - 2) < .02f);
    throw mock::EndSimulation{};
  }
}

void simulate() {
  mock::clockMs = mock::releases = 0;
  mock::onRelease = release;
  try {
    mock::samplingTask(mock::context);
    assert(false);
  } catch (const mock::EndSimulation&) {
    mock::nvsAllowed = true;
  }
}
} // namespace

int main() {
  Wire.respondingAddress = 0x68;
  Wire.registers[0x75] = 0x68;
  Wire.registers[0x3a] = 1;
  setRoll(5);
  imu::CalibrationData known;
  known.accelConfirmed = true;
  assert(imu::writeCalibration(known));
  assert(node.begin(18, 19));
  assert(Wire.sda == 18 && Wire.scl == 19);
  simulate();
  assert(Wire.registers[0x1a] == 4 && Wire.registers[0x19] == 9);
  mock::clockMs += 120;
  nodeimu::Snapshot stale;
  assert(!node.snapshot(stale));
  nodeimu::MountReading expired;
  assert(!node.takeMountReading(expired));
  active = &rebooted;
  assert(rebooted.begin(18, 19));
  simulate();
  assert(mock::nvsWrites == 6); // Two more writes for the new calibration revision and coefficients.
  imu::CalibrationData stored;
  assert(imu::readCalibration(stored) && stored.accel.offsetG.y == .017f);
  std::puts("Node 50 Hz deadline, NVS isolation, reconnect, stale data and baseline reboot restore passed");
}
