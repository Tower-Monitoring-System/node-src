#include "MpuSampler.h"
#include <esp_timer.h>
#include <type_traits>
#include "BaselineStore.h"
#include "SensorCalibration/CalibrationStore.h"

namespace nodeimu {
static_assert(std::is_trivially_copyable<Snapshot>::value &&
              std::is_trivially_copyable<MountReading>::value, "FreeRTOS copies snapshot bytes");

bool MpuSampler::begin(int8_t sda, int8_t scl) {
  if (driver_ || !snapshot_.begin() || !commands_.begin() || !jobs_.begin() || !results_.begin() ||
      !mountReading_.begin()) return false;
  imu::CalibrationData restored;
  if (imu::readCalibration(restored) && calibration_.load(restored)) {
    imu::Baseline baseline;
    if (readBaseline(calibration_.data(), baseline)) inclination_.setCommissionedBaseline(baseline);
  }
  driver_.emplace(wire_, imu::BusConfig{sda, scl, config::kI2cHz, config::kI2cTimeoutMs,
                                      address_, config::kDlpf, config::kReconnectUs});
  busReady_ = driver_->begin();
  // Keep the release schedule independent of Arduino's LoRa/OLED loop.
  return xTaskCreateStaticPinnedToCore(taskEntry, "tower-mpu", kStackBytes, this, 3,
                                       stack_, &taskControl_, 0) != nullptr;
}

bool MpuSampler::snapshot(Snapshot& result) const {
  return snapshot_.peek(result) && esp_timer_get_time() - result.timeUs <= kSnapshotMaxAgeUs;
}

int64_t MpuSampler::requestMountReading() {
  const int64_t now = esp_timer_get_time();
  mountRequested_.store(true, std::memory_order_relaxed);
  return now;
}

bool MpuSampler::takeMountReading(MountReading& result) {
  return mountReading_.take(result) && esp_timer_get_time() - result.sample.timeUs <= kSnapshotMaxAgeUs;
}

bool MpuSampler::requestBaseline() {
  Snapshot current;
  return snapshot(current) && current.connected && current.accelConfirmed && current.gyroConfirmed &&
         !current.capture.active() && current.command != CommandState::Saving &&
         commands_.send({Work::Baseline, {}});
}

bool MpuSampler::requestAccelerometer(imu::AccelCalibration coefficients) {
  Snapshot current;
  if (snapshot_.peek(current) && (current.capture.active() || current.command == CommandState::Saving))
    return false;
  return coefficients.valid() && commands_.send({Work::Accelerometer, coefficients});
}

void MpuSampler::serviceStorage() {
  StorageJob job;
  if (!jobs_.take(job)) return;
  StorageResult result{};
  switch (job.action) {
    case Work::Gyro:
      result.saved = imu::writeCalibration(job.cal);
      break;
    case Work::Baseline:
      result.saved = writeBaseline(job.cal, job.baseline);
      break;
    case Work::Accelerometer:
      // If power is lost between the two NVS keys, the earlier baseline must not be revived.
      result.revisionChanged = advanceCalibrationRevision();
      result.saved = result.revisionChanged && imu::writeCalibration(job.cal);
      break;
    case Work::None:
      break;
  }
  results_.publish(result);
}

void MpuSampler::applyStorageResult(int64_t now) {
  StorageResult result{};
  if (!results_.take(result)) return;
  if (pending_.action == Work::Baseline && result.saved)
    inclination_.setCommissionedBaseline(pending_.baseline);
  if (pending_.action == Work::Accelerometer) {
    if (result.revisionChanged) inclination_.setCommissionedBaseline({});
    if (result.saved) {
      calibration_.load(pending_.cal);
      calibration_.start(now);
      inclination_.interrupt();
      gyroDirty_ = false;
    }
  }
  if (pending_.action != Work::Gyro || !result.saved)
    state_ = result.saved ? CommandState::Saved : CommandState::StorageError;
  pending_.action = Work::None;
}

void MpuSampler::processCommands(int64_t now) {
  if (pending_.action != Work::None) return;
  if (inclination_.takeCompletedBaseline(pending_.baseline)) {
    pending_.action = Work::Baseline;
    pending_.cal = calibration_.data();
    state_ = CommandState::Saving;
  } else {
    Command command{};
    if (commands_.take(command)) {
      const auto& cal = calibration_.data();
      if (inclination_.baselineProgress().active()) return;
      if (command.action == Work::Baseline) {
        const bool accepted = connected_ && cal.accelConfirmed && cal.gyroConfirmed && inclination_.startBaseline(now);
        state_ = accepted ? CommandState::Capturing : CommandState::Rejected;
      } else if (cal.accelConfirmed && sameAccelerometer(cal.accel, command.accel)) {
        state_ = CommandState::Unchanged;
      } else {
        pending_.action = Work::Accelerometer;
        pending_.cal = calibration_.forStorage();
        pending_.cal.accel = command.accel;
        pending_.cal.accelConfirmed = true;
        state_ = CommandState::Saving;
      }
    }
    if (pending_.action == Work::None && gyroDirty_) {
      pending_.action = Work::Gyro;
      pending_.cal = calibration_.forStorage();
      gyroDirty_ = false;
    }
  }
  if (pending_.action != Work::None) jobs_.publish(pending_);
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
      if (inclination_.baselineProgress().active()) state_ = CommandState::Rejected;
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
      mountReading_.publish({sample, cal, measured.absolute, measured.relative, measured.baselineValid});
    }
    const auto progress = inclination_.baselineProgress();
    if (state_ == CommandState::Capturing && progress.state == imu::BaselineState::Timeout)
      state_ = CommandState::Rejected;
    processCommands(now);

    const Snapshot result{measured, now, skippedSlots, sample.status, calibration_.state(),
                          inclination_.baselineProgress(), state_, connected, cal.accelConfirmed,
                          cal.gyroConfirmed};
    snapshot_.publish(result);
  }
}
} // namespace nodeimu
