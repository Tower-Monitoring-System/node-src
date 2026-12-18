#include "MpuSampler.h"
#include "BaselineStore.h"
#include "SensorCalibration/CalibrationStore.h"
#include <Preferences.h>
#include <cassert>
#include <cstdio>

namespace {
nodeimu::MpuSampler node(Wire, 0x68), rebooted(Wire, 0x68);
nodeimu::MpuSampler* active = &node;

void setRoll(float roll) {
  const auto gravity = imu::tilt::gravityVector({roll, 0, NAN});
  // Independently encode the verified Node-to-Sensor fixture mapping.
  const float components[] = {gravity.x, -gravity.y, -gravity.z};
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
    const imu::AccelCalibration measured{{0, -.017f, 0}, {1, 1, 1}};
    if (n == 25) {
      assert(fresh && frame.connected && frame.accelConfirmed && !frame.gyroConfirmed);
      assert(frame.temperatureProfileLoaded == config::kEnableTemperatureCompensation);
      assert(frame.inclination.valid() && fabsf(frame.inclination.absolute.roll - 7) < .02f);
      mock::failWrite = true;
      assert(active->requestAccelerometer(measured));
    }
    if (n == 29) {
      assert(frame.command == nodeimu::CommandState::StorageError && frame.inclination.valid());
      assert(fabsf(frame.inclination.absolute.roll - 7) < .02f);
      mock::failWrite = false;
      assert(active->requestAccelerometer(measured));
    }
    if (n == 35) {
      assert(frame.command == nodeimu::CommandState::Saved);
      assert(frame.accelConfirmed && !frame.gyroConfirmed && !frame.inclination.valid());
      assert(!frame.calibrating && frame.calibration == imu::CalibrationState::Idle);
      assert(!frame.temperatureProfileLoaded);
      assert(frame.inclination.state == nodeimu::InclinationState::WarmingUp);
    }
    if (n == 45) {
      assert(frame.inclination.valid());
      assert(fabsf(frame.inclination.absolute.roll - 6) < .10f);
      assert(active->requestAccelerometer(measured));
    }
    if (n == 49) {
      assert(frame.command == nodeimu::CommandState::Unchanged);
      throw mock::EndSimulation{};
    }
    return;
  }
  if (n == 2) assert(fresh && frame.timeUs == 20000);
  nodeimu::MountReading mount;
  if (n == 20) {
    assert(fresh && frame.connected && frame.accelConfirmed && !frame.gyroConfirmed);
    assert(frame.inclination.valid() && fabsf(frame.inclination.absolute.tilt - 5) < .02f);
    assert(!active->takeMountReading(mount));
    assert(active->requestMountReading() == 400000);
  }
  if (n == 21) {
    assert(active->takeMountReading(mount));
    assert(mount.sample.sequence == 20 && mount.sample.timeUs == frame.timeUs);
    assert(mount.sample.status == imu::SampleStatus::Valid && mount.calibration.accelConfirmed);
    assert(!mount.calibration.gyroConfirmed);
    assert(fabsf(mount.sample.accelerationG.y + sinf(5 * .017453293f)) < .0001f);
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
  if (n == 24) {
    assert(frame.inclination.valid());
    Wire.available = false;
  }
  if (n >= 25 && n <= 27) {
    assert(fresh && frame.connected && frame.sampleStatus == imu::SampleStatus::I2cError);
    assert(!frame.inclination.valid() && isnan(frame.inclination.absolute.roll));
    if (n == 27) Wire.available = true;
  }
  if (n == 28) {
    assert(fresh && frame.connected && frame.inclination.valid());
    assert(fabsf(frame.inclination.absolute.roll - 5) < .02f);
  }
  if (n == 100) {
    assert(fresh && frame.connected && !frame.calibrating && !frame.gyroConfirmed);
    assert(frame.calibration == imu::CalibrationState::Idle && mock::nvsWrites == 1);
    active->setMaintenance(true);
  }
  if (n == 110) {
    assert(frame.canCalibrate && !frame.calibrating && !frame.gyroConfirmed);
    assert(active->requestMaintenance(nodeimu::MaintenanceCommand::Calibrate));
  }
  if (n == 2300) {
    assert(frame.gyroConfirmed && fabsf(frame.inclination.absolute.tilt - 5) < .02f);
    const auto& bytes = mock::nvs.at("imu-cal/coefficients");
    assert(bytes.size() == 52 && (bytes[4] & 2));
    setRoll(7);
  }
  if (n == 2820) {
    assert(fresh && frame.connected && frame.inclination.valid());
    assert(fabsf(frame.inclination.absolute.roll - 7) < .02f);
    assert(frame.timeUs == int64_t(n - 1) * 20000);
    mock::clockMs += 45;
  }
  if (n == 2821) {
    assert(fresh && frame.skippedSlots == 2 && frame.inclination.valid());
    assert(fabsf(frame.inclination.absolute.roll - 7) < .02f);
  }
  if (n == 2840) {
    assert(frame.gyroConfirmed && !frame.canCalibrate);
    Wire.available = false;
  }
  if (n == 2844) {
    assert(fresh && !frame.connected && !frame.inclination.valid());
    assert(!frame.calibrating && !frame.gyroConfirmed && !frame.measurementsReady());
    Wire.available = true;
  }
  if (n == 2939) active->requestMountReading();
  if (n == 2940) {
    assert(fresh && frame.connected && frame.inclination.valid() && !frame.gyroConfirmed);
    assert(fabsf(frame.inclination.absolute.roll - 7) < .02f);
    assert(frame.canCalibrate && !frame.canStartBaseline());
    assert(mock::nvsWrites == 2);
    assert(active->requestMaintenance(nodeimu::MaintenanceCommand::Reset));
  }
  if (n == 5100) {
    assert(frame.canCalibrate && !frame.calibrating && !frame.gyroConfirmed);
    assert(mock::nvsWrites == 3);
    Wire.registers[0x47] = 0x7f; Wire.registers[0x48] = 0xff; // No valid gyro frame before the deadline.
    assert(active->requestMaintenance(nodeimu::MaintenanceCommand::Calibrate));
  }
  if (n == 11150) {
    assert(frame.calibration == imu::CalibrationState::Timeout && frame.canCalibrate);
    assert(!frame.calibrating && !frame.gyroConfirmed && !frame.canStartBaseline());
    assert(mock::nvsWrites == 3);
    Wire.registers[0x47] = 0; Wire.registers[0x48] = 131;
    assert(active->requestMaintenance(nodeimu::MaintenanceCommand::Calibrate));
  }
  if (n == 11151) {
    assert(frame.calibrating);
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
  Wire.registers[0x48] = 131; // A 1 dps sensor Z bias exercises stationary gyro calibration.
  mock::nvs["tower-imu/baseline"] = {10, 20, 30};
  mock::nvs["tower-imu/acc-rev"] = {7, 0, 0, 0};
  const auto earlierRecords = mock::nvs;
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
  const imu::TemperatureProfile profile{{}, {.01f,0,0}, 25, 36.53f, 40};
  assert(imu::writeTemperatureProfile(nodeimu::baselineFrame(known), profile));
  active = &rebooted;
  assert(rebooted.begin(18, 19));
  simulate();
  assert(mock::nvsWrites == 5); // Coefficients, gyro, reset, test profile, and updated accelerometer.
  for (const auto& record : earlierRecords) assert(mock::nvs.at(record.first) == record.second);
  imu::CalibrationData stored;
  assert(imu::readCalibration(stored) && stored.accel.offsetG.y == -.017f);
  std::puts("Node 50 Hz, I2C recovery, stale data, calibration restore and NVS isolation passed");
}
