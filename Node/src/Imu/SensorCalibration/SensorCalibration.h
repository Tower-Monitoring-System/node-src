#pragma once
#include "../ImuTypes.h"
#include "../SignalStatistics/SignalStatistics.h"

namespace imu {

struct CrossAxisCorrection {
  float xy = 0, xz = 0, yx = 0, yz = 0, zx = 0, zy = 0;
  bool empty() const;
  bool operator==(const CrossAxisCorrection& other) const;
};

struct AccelCalibration {
  Vec3 offsetG;
  Vec3 scale{1, 1, 1};
  CrossAxisCorrection crossAxis{};

  static bool fromSixFaces(const Vec3 (&faces)[6], AccelCalibration& result);
  bool valid() const;
  Vec3 apply(Vec3 raw) const;
};

struct TemperatureProfile {
  Vec3 accelGPerC, gyroDpsPerC; // Sensor axes, before accelerometer scale and axis mapping.
  float minC = 0, referenceC = 0, maxC = 0;

  bool valid() const;
  float boundedTemperature(float temperatureC) const;
};

struct CalibrationData {
  AccelCalibration accel;
  Vec3 gyroBiasDps;
  bool accelConfirmed = false, gyroConfirmed = false;
  float gyroBiasTemperatureC = NAN;
  TemperatureProfile thermal{};

  Vec3 acceleration(const Sample& sample) const;
  Vec3 gyroscope(const Sample& sample) const;
};

enum class CalibrationState : uint8_t {
  Idle, WaitingSensor, Checking, Collecting, MotionDetected, SampleRejected, Complete, Timeout, Cancelled
};
enum class CalibrationIssue : uint8_t {
  None, Offline, I2c, Gap, Motion, Gravity, AccelNoise, GyroNoise, SensorData, Timeout, BiasRange, LevelReference, Count
};

struct CalibrationDiagnostics {
  CalibrationIssue last = CalibrationIssue::None;
  uint32_t events[static_cast<unsigned>(CalibrationIssue::Count)]{};
  uint32_t rejected = 0;
  int64_t elapsedUs = 0;
};

class SensorCalibration {
 public:
  void start(int64_t nowUs);
  bool startLevel(int64_t nowUs, Vec3 referenceGravity);
  void cancel();
  void interrupt();
  bool update(const Sample& sample, uint32_t skipped = 0);
  bool setAccelerometer(const AccelCalibration& calibration);
  bool load(const CalibrationData& calibration);
  const CalibrationData& data() const { return data_; }
  CalibrationState state() const { return state_; }
  unsigned collected() const { return count_; }
  bool active() const { return state_ >= CalibrationState::WaitingSensor && state_ <= CalibrationState::SampleRejected; }
  bool stabilityValidated() const;
  bool storedGyroAvailable() const { return storedGyro_; }
  bool levelling() const { return levelling_; }
  CalibrationData forStorage() const;
  const CalibrationDiagnostics& diagnostics() const { return diagnostics_; }

 private:
  CalibrationData data_;
  CalibrationState state_ = CalibrationState::Idle;
  CalibrationDiagnostics diagnostics_;
  int64_t startedUs_ = 0, lastSampleUs_ = 0, lastFrameUs_ = 0;
  Vec3 gravityAnchor_, gyroAnchor_, levelGravity_;
  bool sensorSeen_ = false, storedGyro_ = false, levelling_ = false;
  uint32_t lastSequence_ = 0;
  unsigned count_ = 0, missedInWindow_ = 0;
  SignalStatistics accel_[3], gyro_[3], segmentAccel_[3], segmentGyro_[3], temperature_;
  void note(CalibrationIssue issue, uint32_t count = 1);
  bool reject(CalibrationIssue issue, CalibrationState state, bool restart);
};

} // namespace imu
