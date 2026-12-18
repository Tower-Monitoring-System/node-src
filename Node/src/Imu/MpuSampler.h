#pragma once
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <optional>
#include "MPU6050Driver/MPU6050Driver.h"
#include "TowerInclination.h"

namespace nodeimu {
struct Snapshot {
  Inclination inclination;
  int64_t timeUs = 0;
  bool connected = false;
};

class MpuSampler {
 public:
  MpuSampler(TwoWire& wire, uint8_t address) : wire_(wire), address_(address) {}
  bool begin(int8_t sda, int8_t scl);
  bool snapshot(Snapshot& result) const;

 private:
  static constexpr size_t kStackBytes = 4096;
  TwoWire& wire_;
  uint8_t address_;
  std::optional<imu::MPU6050Driver> driver_;
  imu::SensorCalibration calibration_;
  TowerInclination inclination_;
  bool busReady_ = false, connected_ = false;
  QueueHandle_t queue_ = nullptr;
  StaticQueue_t queueControl_;
  alignas(Snapshot) uint8_t queueStorage_[sizeof(Snapshot)];
  StaticTask_t taskControl_;
  StackType_t stack_[kStackBytes / sizeof(StackType_t)];

  static void taskEntry(void* context);
  void run();
};
} // namespace nodeimu
