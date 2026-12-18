#include "MpuSampler.h"
#include <esp_timer.h>
#include <type_traits>
#include "SensorCalibration/CalibrationStore.h"
#include "BaselineStore.h"

namespace nodeimu {
namespace {
constexpr int64_t kSnapshotMaxAgeUs = 100000;

bool sameAccelerometer(const imu::AccelCalibration& a, const imu::AccelCalibration& b) {
  return a.offsetG.x == b.offsetG.x && a.offsetG.y == b.offsetG.y && a.offsetG.z == b.offsetG.z &&
         a.scale.x == b.scale.x && a.scale.y == b.scale.y && a.scale.z == b.scale.z && a.crossAxis == b.crossAxis;
}
} // namespace

static_assert(std::is_trivially_copyable<Snapshot>::value &&
              std::is_trivially_copyable<MountReading>::value, "FreeRTOS copies snapshot bytes");

bool MpuSampler::begin(int8_t sda, int8_t scl) {
  if (driver_ || !snapshot_.begin() || !accelerometerCommands_.begin() || !calibrationWrites_.begin() ||
      !calibrationResults_.begin() || !mountReading_.begin() || !maintenanceCommands_.begin() ||
      !baselineWrites_.begin() || !baselineResults_.begin()) return false;
  imu::CalibrationData restored;
  if (imu::readCalibration(restored)) calibration_.load(restored);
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
  if (snapshot_.peek(current) && (current.command == CommandState::Saving || current.baseline.active()))
    return false;
  return coefficients.valid() && accelerometerCommands_.send(coefficients);
}

bool MpuSampler::requestMaintenance(MaintenanceCommand command) {
  if (!maintenance_.load(std::memory_order_acquire)) return false;
  Snapshot current;
  if (command != MaintenanceCommand::Cancel) {
    if (!snapshot(current) || !current.connected || current.calibrating || current.baseline.active() ||
        current.command == CommandState::Saving) return false;
    if (command == MaintenanceCommand::Calibrate && !current.canCalibrate) return false;
    if (command == MaintenanceCommand::Baseline && !current.baseline.ready) return false;
  }
  return maintenanceCommands_.send(command);
}

void MpuSampler::serviceStorage() {
  BaselineRecord pose;
  if (baselineWrites_.take(pose)) baselineResults_.publish(writeBaseline(pose));
  imu::CalibrationData coefficients;
  if (calibrationWrites_.take(coefficients)) calibrationResults_.publish(imu::writeCalibration(coefficients));
}

void MpuSampler::applyStorageResult(int64_t now) {
  bool saved = false;
  if (baselineResults_.take(saved)) baseline_.finishWrite(saved);
  if (!calibrationResults_.take(saved)) return;
  if (pending_ == Work::Accelerometer && saved) {
    // A failed write leaves the running coefficients and the filter state intact.
    calibration_.load(pendingCalibration_);
    baselineFrame_ = baselineFrame(calibration_.data());
    calibration_.start(now);
    inclination_.interrupt();
    gyroDirty_ = false;
  }
  if (pending_ == Work::Accelerometer || !saved)
    state_ = saved ? CommandState::Saved : CommandState::StorageError;
  pending_ = Work::None;
}

void MpuSampler::queueCalibrationWrite() {
  if (pending_ != Work::None || baseline_.active()) return;
  imu::AccelCalibration requested;
  if (accelerometerCommands_.take(requested)) {
    const auto& cal = calibration_.data();
    if (cal.accelConfirmed && sameAccelerometer(cal.accel, requested)) {
      state_ = CommandState::Unchanged;
    } else {
      pending_ = Work::Accelerometer;
      pendingCalibration_ = calibration_.forStorage();
      pendingCalibration_.accel = requested;
      pendingCalibration_.accelConfirmed = true;
      state_ = CommandState::Saving;
      calibrationWrites_.publish(pendingCalibration_);
      return;
    }
  }
  if (gyroDirty_) {
    pending_ = Work::Gyro;
    gyroDirty_ = false;
    calibrationWrites_.publish(calibration_.forStorage());
  }
}

void MpuSampler::updateMaintenance(const imu::Sample& sample, const Inclination& measured, int64_t now) {
  const bool enabled = maintenance_.load(std::memory_order_acquire);
  if (!calibration_.active()) webCalibration_ = false;
  if (!enabled && webCalibration_) {
    calibration_.cancel();
    webCalibration_ = false;
  }

  MaintenanceCommand command{};
  const bool requested = maintenanceCommands_.take(command) && enabled;
  if (requested && command == MaintenanceCommand::Cancel) {
    if (baseline_.active()) baseline_.cancel();
    else if (calibration_.active()) calibration_.cancel();
  }

  const bool validating = baseline_.state() == BaselineState::Validating;
  const bool calibrating = calibration_.active() || pending_ == Work::Accelerometer;
  baseline_.observe(sample, measured, calibration_.data(), enabled, connected_, calibrating, now);

  if (requested && !baseline_.active()) {
    if (command == MaintenanceCommand::Calibrate && connected_ && !calibrating) {
      calibration_.start(now);
      baseline_.cancel();
      webCalibration_ = true;
    } else if (command == MaintenanceCommand::Baseline) {
      baseline_.start(now, connected_ && !calibrating && calibration_.data().gyroConfirmed);
    }
  }

  BaselineRecord record;
  if (validating && maintenance_.load(std::memory_order_acquire) && baseline_.takeWrite(baselineFrame_, record)) baselineWrites_.publish(record);
}

void MpuSampler::taskEntry(void* context) { static_cast<MpuSampler*>(context)->run(); }

void MpuSampler::run() {
  constexpr TickType_t period = pdMS_TO_TICKS(config::kSampleIntervalUs / 1000);
  static_assert(period && uint64_t(period) * 1000000 / configTICK_RATE_HZ == config::kSampleIntervalUs,
                "The MPU sampling period must be a whole number of scheduler ticks");
  TickType_t wake = xTaskGetTickCount();
  uint32_t sequence = 0, skippedSlots = 0;
  int64_t nextBusRetry = esp_timer_get_time() + config::kReconnectUs;
  calibration_.start(esp_timer_get_time());

  for (;;) {
    vTaskDelayUntil(&wake, period);
    const uint32_t skipped = (xTaskGetTickCount() - wake) / period;
    wake += skipped * period;
    sequence += skipped + 1;
    skippedSlots += skipped;
    const bool mountRequested = mountRequested_.load(std::memory_order_relaxed) &&
                                mountRequested_.exchange(false, std::memory_order_relaxed);
    const int64_t now = esp_timer_get_time();
    applyStorageResult(now);
    if (!busReady_ && now >= nextBusRetry) {
      busReady_ = driver_->begin();
      nextBusRetry = now + config::kReconnectUs;
    }
    const auto sample = driver_->read(now, sequence);
    const bool connected = driver_->connected();
    if (connected_ && !connected) {
      inclination_.interrupt();
      const auto retained = calibration_.forStorage();
      calibration_.load(retained);
      calibration_.start(now);
    }
    connected_ = connected;
    if (calibration_.state() == imu::CalibrationState::Timeout) calibration_.start(now);
    if (calibration_.active() && calibration_.update(sample, skipped)) gyroDirty_ = true;
    const auto& cal = calibration_.data();
    const auto measured = inclination_.update(sample, cal);
    if (mountRequested) {
      // Copy the matching raw sample and calibration. Frame conversion and UART stay in the loop.
      mountReading_.publish({sample, cal, measured.absolute});
    }
    queueCalibrationWrite();

    updateMaintenance(sample, measured, esp_timer_get_time());
    const auto baseline = baseline_.view(baselineFrame_);
    const bool calibrating = calibration_.active();
    const bool canCalibrate = connected && !calibrating && pending_ != Work::Accelerometer && !baseline.active();
    const Snapshot result{measured, now, skippedSlots, sequence, sample.status, calibration_.state(),
                          state_, connected, cal.accelConfirmed, cal.gyroConfirmed,
                          calibrating, canCalibrate, baseline};
    snapshot_.publish(result);
  }
}
} // namespace nodeimu
