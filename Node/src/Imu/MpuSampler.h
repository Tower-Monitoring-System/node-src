#pragma once
#include <Wire.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <atomic>
#include <optional>
#include "MPU6050Driver/MPU6050Driver.h"
#include "BaselineCapture.h"
#include "TowerInclination.h"

namespace nodeimu {
enum class MaintenanceCommand : uint8_t { Calibrate, Baseline, Cancel, Reset };
enum class CommandState : uint8_t { Idle, Saving, Saved, StorageError, Unchanged };

enum class ResetState : uint8_t { Idle, Clearing, Cleared, Error };

struct Snapshot {
  Inclination inclination;
  int64_t timeUs = 0;
  uint32_t skippedSlots = 0, sequence = 0;
  imu::SampleStatus sampleStatus = imu::SampleStatus::Offline;
  imu::CalibrationState calibration = imu::CalibrationState::Idle;
  CommandState command = CommandState::Idle;
  bool connected = false, accelConfirmed = false, gyroConfirmed = false;
  bool calibrating = false, canCalibrate = false;
  BaselineView baseline;
  uint32_t controlRevision = 0;
  ResetState reset = ResetState::Idle;
  bool gyroSaveFailed = false, canReset = false;
  float imuTemperatureC = NAN, gyroBiasTemperatureC = NAN;
  bool calibrationPendingSave = false;
  bool temperatureProfileLoaded = false;

  bool canStartBaseline() const {
    return connected && gyroConfirmed && !calibrating && !baseline.active() &&
           !baseline.saved.samples && command != CommandState::Saving &&
           reset != ResetState::Clearing;
  }
  bool canCancel() const {
    return (calibrating && !calibrationPendingSave) ||
           (baseline.active() && baseline.state != BaselineState::Saving);
  }
  bool measurementsReady() const {
    return connected && gyroConfirmed && !calibrating && baseline.confirmed && reset != ResetState::Clearing;
  }
};

struct MountReading {
  imu::Sample sample;
  imu::CalibrationData calibration;
  imu::Angles absolute;
};

class MpuSampler {
 public:
  MpuSampler(TwoWire& wire, uint8_t address) : wire_(wire), address_(address) {}
  bool begin(int8_t sda, int8_t scl);
  bool snapshot(Snapshot& result) const;
  bool requestAccelerometer(imu::AccelCalibration coefficients);
  // Maintenance UART stages the profile for the next boot.
  bool storeTemperatureProfile(const imu::TemperatureProfile& profile);
  bool removeTemperatureProfile();
  bool requestMaintenance(MaintenanceCommand command);
  void setMaintenance(bool enabled) { maintenance_.store(enabled, std::memory_order_release); }
  void serviceStorage();
  int64_t requestMountReading();
  bool takeMountReading(MountReading& result);

 private:
  enum class Work : uint8_t { None, Gyro, Accelerometer, Baseline, Reset };

  struct StorageRequest {
    uint32_t id;
    Work work;
    imu::CalibrationData calibration;
    BaselineRecord baseline;
  };

  struct StorageResult { uint32_t id; bool saved; };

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
  BaselineCapture baseline_;
  uint32_t baselineFrame_ = 0;
  std::atomic<bool> maintenance_{false};
  Work pending_ = Work::None;
  uint32_t storageId_ = 0, controlRevision_ = 0;
  int64_t storageDeadline_ = 0;
  imu::CalibrationData pendingCalibration_;
  ResetState reset_ = ResetState::Idle;
  CommandState state_ = CommandState::Idle;
  bool busReady_ = false, connected_ = false, gyroSaveFailed_ = false;
  Mailbox<Snapshot> snapshot_;
  Mailbox<MountReading> mountReading_;
  std::atomic<bool> mountRequested_{false};
  Mailbox<imu::AccelCalibration> accelerometerCommands_;
  Mailbox<MaintenanceCommand> maintenanceCommands_;
  Mailbox<StorageRequest> storageWrites_;
  Mailbox<StorageResult> storageResults_;
  StaticTask_t taskControl_;
  StackType_t stack_[kStackBytes / sizeof(StackType_t)];

  static void taskEntry(void* context);
  void run();
  void startStorage(Work work, int64_t now, const BaselineRecord& record = {});
  void applyStorageResult(int64_t now);
  void discardStorage();
  void invalidateGyro();
  void queueAccelerometerWrite(int64_t now);
  void updateMaintenance(const imu::Sample& sample, const Inclination& measured, int64_t now);
};
} // namespace nodeimu
