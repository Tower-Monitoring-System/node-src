#pragma once
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <atomic>
#include <optional>
#include "MPU6050Driver/MPU6050Driver.h"
#include "TowerInclination.h"

namespace nodeimu {
enum class CommandState : uint8_t { Idle, Rejected, Capturing, Saving, Saved, StorageError, Unchanged };

struct Snapshot {
  Inclination inclination;
  int64_t timeUs = 0;
  uint32_t skippedSlots = 0;
  imu::SampleStatus sampleStatus = imu::SampleStatus::Offline;
  imu::CalibrationState calibration = imu::CalibrationState::Idle;
  imu::BaselineProgress capture;
  CommandState command = CommandState::Idle;
  bool connected = false, accelConfirmed = false, gyroConfirmed = false;
};

struct MountReading {
  imu::Sample sample;
  imu::CalibrationData calibration;
  imu::Angles absolute, relative;
  bool baselineValid = false;
};

class MpuSampler {
 public:
  MpuSampler(TwoWire& wire, uint8_t address) : wire_(wire), address_(address) {}
  bool begin(int8_t sda, int8_t scl);
  bool snapshot(Snapshot& result) const;
  bool requestBaseline();
  bool requestAccelerometer(imu::AccelCalibration coefficients);
  void serviceStorage();
  int64_t requestMountReading();
  bool takeMountReading(MountReading& result);

 private:
  enum class Work : uint8_t { None, Gyro, Baseline, Accelerometer };
  struct Command { Work action; imu::AccelCalibration accel; };
  struct StorageJob { Work action = Work::None; imu::CalibrationData cal; imu::Baseline baseline; };
  struct StorageResult { bool saved, revisionChanged; };

  template <typename T>
  struct Mailbox {
    StaticQueue_t control;
    alignas(T) uint8_t buffer[sizeof(T)];
    QueueHandle_t handle = nullptr;

    bool begin() { return (handle = xQueueCreateStatic(1, sizeof(T), buffer, &control)) != nullptr; }
    bool peek(T& value) const { return handle && xQueuePeek(handle, &value, 0) == pdTRUE; }
    bool take(T& value) { return handle && xQueueReceive(handle, &value, 0) == pdTRUE; }
    bool send(const T& value) { return handle && xQueueSend(handle, &value, 0) == pdTRUE; }
    void publish(const T& value) { xQueueOverwrite(handle, &value); }
  };

  static constexpr size_t kStackBytes = 4096;
  TwoWire& wire_;
  uint8_t address_;
  std::optional<imu::MPU6050Driver> driver_;
  imu::SensorCalibration calibration_;
  TowerInclination inclination_;
  StorageJob pending_;
  CommandState state_ = CommandState::Idle;
  bool busReady_ = false, connected_ = false, gyroDirty_ = false;
  Mailbox<Snapshot> snapshot_;
  Mailbox<MountReading> mountReading_;
  std::atomic<bool> mountRequested_{false};
  Mailbox<Command> commands_;
  Mailbox<StorageJob> jobs_;
  Mailbox<StorageResult> results_;
  StaticTask_t taskControl_;
  StackType_t stack_[kStackBytes / sizeof(StackType_t)];

  static void taskEntry(void* context);
  void run();
  void applyStorageResult(int64_t now);
  void processCommands(int64_t now);
};
} // namespace nodeimu
