#include "MpuSampler.h"
#include <esp_timer.h>
#include <type_traits>
#include "SensorCalibration/CalibrationStore.h"
#include "BaselineStore.h"

namespace nodeimu {
namespace {
constexpr int64_t kSnapshotMaxAgeUs = 100000;
constexpr int64_t kStorageTimeoutUs = 5000000;

bool sameAccelerometer(const imu::AccelCalibration& a, const imu::AccelCalibration& b) {
  return a.offsetG.x == b.offsetG.x && a.offsetG.y == b.offsetG.y && a.offsetG.z == b.offsetG.z &&
         a.scale.x == b.scale.x && a.scale.y == b.scale.y && a.scale.z == b.scale.z && a.crossAxis == b.crossAxis;
}
imu::CalibrationData readNodeCalibration() {
  imu::CalibrationData restored;
  if (imu::readCalibration(restored) && !restored.accel.crossAxis.empty())
    restored.accelConfirmed = false;
  return restored;
}
} // namespace

static_assert(std::is_trivially_copyable<Snapshot>::value &&
              std::is_trivially_copyable<MountReading>::value, "FreeRTOS copies snapshot bytes");

bool MpuSampler::begin(int8_t sda, int8_t scl) {
  if (driver_ || !snapshot_.begin() || !accelerometerCommands_.begin() || !mountReading_.begin() ||
      !maintenanceCommands_.begin() || !storageWrites_.begin() || !storageResults_.begin()) return false;
  auto restored = readNodeCalibration();
  if (config::kEnableTemperatureCompensation)
    imu::readTemperatureProfile(baselineFrame(restored), restored.thermal);
  calibration_.load(restored);
  baselineFrame_ = baselineFrame(calibration_.data());
  BaselineRecord baseline;
  if (readBaseline(baseline)) baseline_.restore(baseline);
  driver_.emplace(wire_, imu::BusConfig{sda, scl, config::kI2cHz, config::kI2cTimeoutMs,
                                      address_, config::kDlpf, config::kReconnectUs});
  busReady_ = driver_->begin();
  // Keep the release schedule independent of Arduino's LoRa/OLED loop.
  return xTaskCreateStaticPinnedToCore(taskEntry, "tower-mpu", kStackBytes, this, 3,
                                       stack_, &taskControl_, 0) != nullptr;
}

bool MpuSampler::snapshot(Snapshot& result) const {
  if (!snapshot_.peek(result)) return false;
  const int64_t age = esp_timer_get_time() - result.timeUs;
  return age >= 0 && age <= kSnapshotMaxAgeUs;
}

int64_t MpuSampler::requestMountReading() {
  const int64_t now = esp_timer_get_time();
  mountRequested_.store(true, std::memory_order_relaxed);
  return now;
}

bool MpuSampler::takeMountReading(MountReading& result) {
  return mountReading_.take(result) && esp_timer_get_time() - result.sample.timeUs <= kSnapshotMaxAgeUs;
}

bool MpuSampler::requestAccelerometer(imu::AccelCalibration coefficients) {
  Snapshot current;
  if (snapshot_.peek(current) &&
      (current.command == CommandState::Saving || current.calibrating || current.baseline.active() ||
       current.reset == ResetState::Clearing))
    return false;
  return coefficients.crossAxis.empty() && coefficients.valid() && accelerometerCommands_.send(coefficients);
}

bool MpuSampler::storeTemperatureProfile(const imu::TemperatureProfile& profile) {
  return config::kEnableTemperatureCompensation &&
         imu::writeTemperatureProfile(baselineFrame(readNodeCalibration()), profile);
}

bool MpuSampler::removeTemperatureProfile() { return imu::clearTemperatureProfile(); }

bool MpuSampler::requestMaintenance(MaintenanceCommand command) {
  if (!maintenance_.load(std::memory_order_acquire)) return false;
  Snapshot current;
  if (!snapshot(current)) return false;
  const bool busy = current.calibrating || current.baseline.active();
  switch (command) {
    case MaintenanceCommand::Calibrate:
      if (!current.canCalibrate) return false;
      break;
    case MaintenanceCommand::Baseline:
      if (!current.canStartBaseline()) return false;
      break;
    case MaintenanceCommand::Cancel:
      if (!current.canCancel()) return false;
      break;
    case MaintenanceCommand::Reset:
      if (!current.canReset || busy) return false;
      break;
  }
  return maintenanceCommands_.send(command);
}

void MpuSampler::serviceStorage() {
  StorageRequest request;
  if (!storageWrites_.take(request)) return;
  bool saved = false;
  switch (request.work) {
    case Work::Baseline: saved = writeBaseline(request.baseline); break;
    case Work::Reset: saved = imu::writeCalibration(request.calibration) && clearBaseline(); break;
    case Work::Gyro:
    case Work::Accelerometer: saved = imu::writeCalibration(request.calibration); break;
    case Work::None: return;
  }
  storageResults_.publish({request.id, saved});
}

void MpuSampler::startStorage(Work work, int64_t now, const BaselineRecord& record) {
  pending_ = work;
  storageDeadline_ = now + kStorageTimeoutUs;
  storageWrites_.publish({++storageId_, work, pendingCalibration_, record});
}

void MpuSampler::discardStorage() {
  StorageRequest request;
  storageWrites_.take(request);
  pending_ = Work::None;
}

void MpuSampler::invalidateGyro() {
  calibration_.cancel();
  calibration_.load(calibration_.forStorage());
}

void MpuSampler::applyStorageResult(int64_t now) {
  StorageResult result{};
  // An acknowledgement from a cancelled or timed-out write cannot advance the current workflow.
  const bool received = storageResults_.take(result) && result.id == storageId_;
  if (pending_ == Work::None) return;
  if (!received) {
    // A queued write can expire. Once the loop has taken it, wait for the
    // authoritative flash result so the on-screen and reboot states agree.
    if (pending_ == Work::Accelerometer || now < storageDeadline_) return;
    StorageRequest queued;
    if (!storageWrites_.take(queued) || queued.id != storageId_) return;
  }
  const bool saved = received && result.saved;
  switch (pending_) {
    case Work::Baseline:
      baseline_.finishWrite(saved);
      break;
    case Work::Gyro:
      gyroSaveFailed_ = !saved;
      if (!saved || !connected_) invalidateGyro();
      break;
    case Work::Reset:
      if (saved) {
        calibration_.load(pendingCalibration_);
        baseline_.clear();
        gyroSaveFailed_ = false;
      }
      reset_ = saved ? ResetState::Cleared : ResetState::Error;
      break;
    case Work::Accelerometer:
      if (saved) {
        calibration_.load(pendingCalibration_);
        baselineFrame_ = baselineFrame(calibration_.data());
        baseline_.restart();
        inclination_.interrupt();
      }
      state_ = saved ? CommandState::Saved : CommandState::StorageError;
      break;
    case Work::None: break;
  }
  discardStorage();
}

void MpuSampler::queueAccelerometerWrite(int64_t now) {
  if (pending_ != Work::None || baseline_.active() || calibration_.active()) return;
  imu::AccelCalibration requested;
  if (!accelerometerCommands_.take(requested)) return;
  const auto& cal = calibration_.data();
  if (cal.accelConfirmed && sameAccelerometer(cal.accel, requested)) {
    state_ = CommandState::Unchanged;
    return;
  }
  pendingCalibration_ = calibration_.forStorage();
  pendingCalibration_.accel = requested;
  pendingCalibration_.accelConfirmed = true;
  pendingCalibration_.thermal = {};
  state_ = CommandState::Saving;
  startStorage(Work::Accelerometer, now);
}

void MpuSampler::updateMaintenance(const imu::Sample& sample, const Inclination& measured, int64_t now) {
  const bool enabled = maintenance_.load(std::memory_order_acquire);
  if (!enabled && calibration_.active()) invalidateGyro();

  MaintenanceCommand command{};
  const bool requested = maintenanceCommands_.take(command) && enabled;
  if (requested) ++controlRevision_;
  if (requested && command == MaintenanceCommand::Cancel) {
    if (baseline_.active()) baseline_.cancel();
    else if (calibration_.active()) invalidateGyro();
  }

  const bool calibrating = calibration_.active() || pending_ != Work::None;
  baseline_.observe(sample, measured, calibration_.data(), enabled, connected_, calibrating, now);

  if (requested && !baseline_.active() && !calibrating) {
    if (command == MaintenanceCommand::Calibrate && connected_) {
      invalidateGyro();
      baseline_.restart();
      reset_ = ResetState::Idle;
      gyroSaveFailed_ = false;
      calibration_.start(now);
    } else if (command == MaintenanceCommand::Baseline) {
      // Preserve the saved pose even if the accelerometer frame has changed.
      if (!baseline_.view(baselineFrame_).saved.samples)
        baseline_.start(now, connected_ && calibration_.data().gyroConfirmed);
    } else if (command == MaintenanceCommand::Reset) {
      calibration_.cancel();
      pendingCalibration_ = calibration_.data();
      pendingCalibration_.gyroConfirmed = false;
      pendingCalibration_.gyroBiasDps = {};
      pendingCalibration_.gyroBiasTemperatureC = NAN;
      reset_ = ResetState::Clearing;
      startStorage(Work::Reset, now);
    }
  }

  BaselineRecord record;
  if (baseline_.state() == BaselineState::Validating) {
    if (baseline_.takeWrite(baselineFrame_, record)) startStorage(Work::Baseline, now, record);
  }
}

void MpuSampler::taskEntry(void* context) { static_cast<MpuSampler*>(context)->run(); }

void MpuSampler::run() {
  constexpr TickType_t period = pdMS_TO_TICKS(config::kSampleIntervalUs / 1000);
  static_assert(period && uint64_t(period) * 1000000 / configTICK_RATE_HZ == config::kSampleIntervalUs,
                "The MPU sampling period must be a whole number of scheduler ticks");
  TickType_t wake = xTaskGetTickCount();
  uint32_t sequence = 0, skippedSlots = 0;
  int64_t nextBusRetry = esp_timer_get_time() + config::kReconnectUs;

  for (;;) {
    vTaskDelayUntil(&wake, period);
    const uint32_t skipped = (xTaskGetTickCount() - wake) / period;
    wake += skipped * period;
    sequence += skipped + 1;
    skippedSlots += skipped;
    const bool mountRequested = mountRequested_.load(std::memory_order_relaxed) &&
                                mountRequested_.exchange(false, std::memory_order_relaxed);
    const int64_t now = esp_timer_get_time();
    if (!busReady_ && now >= nextBusRetry) {
      busReady_ = driver_->begin();
      nextBusRetry = now + config::kReconnectUs;
    }
    const auto sample = driver_->read(now, sequence);
    const bool connected = driver_->connected();
    if (connected_ && !connected) {
      inclination_.interrupt();
      // A re-probed device may have reset or been replaced. Resume from acceleration
      // until the gyro is confirmed again while stationary.
      invalidateGyro();
    }
    connected_ = connected;
    applyStorageResult(now);
    const auto& cal = calibration_.data();
    const auto measured = inclination_.update(sample, cal);
    if (mountRequested) {
      // Copy the matching raw sample and calibration. Frame conversion and UART stay in the loop.
      mountReading_.publish({sample, cal, measured.absolute});
    }
    updateMaintenance(sample, measured, esp_timer_get_time());
    if (calibration_.active() && calibration_.update(sample, skipped)) {
      pendingCalibration_ = calibration_.forStorage();
      startStorage(Work::Gyro, now);
    }
    queueAccelerometerWrite(now);

    const auto baseline = baseline_.view(baselineFrame_);
    const bool calibrating = calibration_.active() || pending_ == Work::Gyro;
    const bool gyroConfirmed = cal.gyroConfirmed && !calibrating;
    const bool idle = pending_ == Work::None && !calibrating && !baseline.active();
    const bool canCalibrate = connected && idle && !gyroConfirmed;
    const bool canReset = idle;
    const Snapshot result{measured, now, skippedSlots, sequence, sample.status, calibration_.state(),
                          state_, connected, cal.accelConfirmed, gyroConfirmed, calibrating, canCalibrate,
                          baseline, controlRevision_, reset_, gyroSaveFailed_, canReset, sample.temperatureC,
                          cal.gyroBiasTemperatureC, pending_ == Work::Gyro,
                          cal.thermal.maxC > cal.thermal.minC};
    snapshot_.publish(result);
  }
}
} // namespace nodeimu
