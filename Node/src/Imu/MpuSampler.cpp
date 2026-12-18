#include "MpuSampler.h"
#include <esp_timer.h>
#include <type_traits>

namespace nodeimu {
static_assert(std::is_trivially_copyable<Snapshot>::value, "FreeRTOS copies snapshot bytes");

bool MpuSampler::begin(int8_t sda, int8_t scl) {
  if (queue_) return false;
  const imu::AccelCalibration coefficients{
      {config::kAccelOffsetG[0], config::kAccelOffsetG[1], config::kAccelOffsetG[2]},
      {config::kAccelCorrection[0], config::kAccelCorrection[1], config::kAccelCorrection[2]}};
  if (!calibration_.setAccelerometer(coefficients)) return false;
  queue_ = xQueueCreateStatic(1, sizeof(Snapshot), queueStorage_, &queueControl_);
  if (!queue_) return false;
  driver_.emplace(wire_, imu::BusConfig{sda, scl, config::kI2cHz, config::kI2cTimeoutMs,
                                      address_, config::kDlpf, config::kReconnectUs});
  busReady_ = driver_->begin();
  // Keep the release schedule independent of Arduino's LoRa/OLED loop.
  return xTaskCreateStaticPinnedToCore(taskEntry, "tower-mpu", kStackBytes, this, 3,
                                       stack_, &taskControl_, 0) != nullptr;
}

bool MpuSampler::snapshot(Snapshot& result) const {
  return queue_ && xQueuePeek(queue_, &result, 0) == pdTRUE &&
         esp_timer_get_time() - result.timeUs <= config::kSnapshotMaxAgeUs;
}

void MpuSampler::taskEntry(void* context) { static_cast<MpuSampler*>(context)->run(); }

void MpuSampler::run() {
  constexpr TickType_t period = pdMS_TO_TICKS(config::kSampleIntervalUs / 1000);
  static_assert(period && uint64_t(period) * 1000000 / configTICK_RATE_HZ == config::kSampleIntervalUs,
                "The MPU sampling period must be a whole number of scheduler ticks");
  TickType_t wake = xTaskGetTickCount();
  uint32_t sequence = 0;
  int64_t nextBusRetry = esp_timer_get_time() + config::kReconnectUs;
  calibration_.start(esp_timer_get_time());

  for (;;) {
    vTaskDelayUntil(&wake, period);
    const uint32_t skipped = (xTaskGetTickCount() - wake) / period;
    wake += skipped * period;
    sequence += skipped + 1;
    const int64_t now = esp_timer_get_time();
    if (!busReady_ && now >= nextBusRetry) {
      busReady_ = driver_->begin();
      nextBusRetry = now + config::kReconnectUs;
    }
    const auto sample = driver_->read(now, sequence);
    const bool connected = driver_->connected();
    if (connected_ && !connected) {
      inclination_.interrupt();
      // Retain the per-sensor accelerometer coefficients and recheck gyro bias.
      calibration_.load(calibration_.forStorage());
      calibration_.start(now);
    }
    connected_ = connected;
    if (calibration_.state() == imu::CalibrationState::Timeout) calibration_.start(now);
    if (calibration_.active()) calibration_.update(sample, skipped);
    const Snapshot result{inclination_.update(sample, calibration_.data()), now, connected};
    xQueueOverwrite(queue_, &result);
  }
}
} // namespace nodeimu
