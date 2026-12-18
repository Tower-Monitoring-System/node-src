#ifndef TOWER_SENSORS_H
#define TOWER_SENSORS_H

#include <Arduino.h>
#include <Wire.h>

#include "../Imu/MpuSampler.h"

namespace TowerSensorConfig {
// Bat de xem du lieu ADC da loc. Mac dinh OFF de khong spam Serial.
constexpr bool ADC_DIAGNOSTICS_ENABLED = false;
constexpr uint32_t ADC_DIAGNOSTIC_INTERVAL_MS = 3000UL;

// LM35 / GPIO4, ADC2 voi attenuation 0 dB. Calibration la anh xa tu mV do
// boi analogReadMilliVolts() sang mV VOM. Diem 2 duoc khoi tao tu phep do
// hien tai 384.0 mV -> 335.2 mV; cap nhat ca hai diem khi co hai muc VOM.
constexpr uint32_t LM35_SAMPLE_INTERVAL_MS = 10UL;
constexpr uint32_t LM35_INVALID_TIMEOUT_MS = 2500UL;
constexpr uint8_t LM35_SAMPLE_COUNT = 15;
constexpr uint8_t LM35_TRIM_SAMPLES_PER_SIDE = 3;
constexpr uint8_t LM35_WARMUP_SAMPLE_COUNT = 2;
constexpr uint16_t LM35_ADC_MAX_VALID_MV = 950U;
constexpr float LM35_CALIBRATION_INPUT_POINT_1_MV = 0.0F;
constexpr float LM35_CALIBRATION_REFERENCE_POINT_1_MV = 0.0F;
constexpr float LM35_CALIBRATION_INPUT_POINT_2_MV = 384.0F;
constexpr float LM35_CALIBRATION_REFERENCE_POINT_2_MV = 335.2F;
constexpr float LM35_CALIBRATION_GAIN =
    (LM35_CALIBRATION_REFERENCE_POINT_2_MV -
     LM35_CALIBRATION_REFERENCE_POINT_1_MV) /
    (LM35_CALIBRATION_INPUT_POINT_2_MV -
     LM35_CALIBRATION_INPUT_POINT_1_MV);
constexpr float LM35_CALIBRATION_OFFSET_MV =
    LM35_CALIBRATION_REFERENCE_POINT_1_MV -
    (LM35_CALIBRATION_GAIN * LM35_CALIBRATION_INPUT_POINT_1_MV);
constexpr float LM35_MV_PER_DEGREE_C = 10.0F;
constexpr float LM35_FILTER_ALPHA = 0.18F;

// Battery LiFePO4 4S: dung gia tri dien tro da do tren PCB, khong dung ratio
// danh nghia 5.0. Calibration Battery duoc ap dung sau khi nhan ratio.
constexpr float BATTERY_R7_KILOOHMS = 29.60F;
constexpr float BATTERY_R8_KILOOHMS = 7.57F;
constexpr float BATTERY_DIVIDER_RATIO =
    (BATTERY_R7_KILOOHMS + BATTERY_R8_KILOOHMS) /
    BATTERY_R8_KILOOHMS;

// Diem 12.30489 V la ket qua cua mau 12.53 V cu sau khi thay ratio 5.0 bang
// ratio dien tro thuc. VOM tai cung thoi diem la 12.23 V. Thay hai cap diem
// nay bang hai muc pin khac nhau de co calibration gain + offset day du.
constexpr float BATTERY_CALIBRATION_INPUT_POINT_1_VOLTS = 0.0F;
constexpr float BATTERY_CALIBRATION_REFERENCE_POINT_1_VOLTS = 0.0F;
constexpr float BATTERY_CALIBRATION_INPUT_POINT_2_VOLTS = 12.3048904F;
constexpr float BATTERY_CALIBRATION_REFERENCE_POINT_2_VOLTS = 12.23F;
constexpr float BATTERY_CALIBRATION_GAIN =
    (BATTERY_CALIBRATION_REFERENCE_POINT_2_VOLTS -
     BATTERY_CALIBRATION_REFERENCE_POINT_1_VOLTS) /
    (BATTERY_CALIBRATION_INPUT_POINT_2_VOLTS -
     BATTERY_CALIBRATION_INPUT_POINT_1_VOLTS);
constexpr float BATTERY_CALIBRATION_OFFSET_VOLTS =
    BATTERY_CALIBRATION_REFERENCE_POINT_1_VOLTS -
    (BATTERY_CALIBRATION_GAIN *
     BATTERY_CALIBRATION_INPUT_POINT_1_VOLTS);
constexpr float BATTERY_MIN_VALID_VOLTS = 5.0F;
constexpr float BATTERY_MAX_VALID_VOLTS = 15.5F;
constexpr uint16_t BATTERY_ADC_MIN_VALID_MV = 100U;
constexpr uint16_t BATTERY_ADC_MAX_VALID_MV = 3100U;

constexpr uint32_t BATTERY_SETTLING_TIME_MS = 50UL;
constexpr uint32_t BATTERY_MEASUREMENT_TIMEOUT_MS = 1500UL;
constexpr uint8_t BATTERY_SAMPLE_COUNT = 15;
constexpr uint8_t BATTERY_MAX_SAMPLE_ATTEMPTS = 24;
constexpr uint8_t BATTERY_SAMPLES_PER_UPDATE = 4;
constexpr uint8_t BATTERY_WARMUP_SAMPLE_COUNT = 2;
constexpr uint8_t BATTERY_TRIM_SAMPLES_PER_SIDE = 3;
constexpr uint8_t BATTERY_MIN_VALID_SAMPLES = 9;
constexpr float BATTERY_FILTER_ALPHA = 0.25F;

static_assert(LM35_CALIBRATION_INPUT_POINT_2_MV !=
                  LM35_CALIBRATION_INPUT_POINT_1_MV,
              "LM35 calibration points must have different inputs");
static_assert(BATTERY_R8_KILOOHMS > 0.0F,
              "Battery lower divider resistor must be positive");
static_assert(BATTERY_CALIBRATION_INPUT_POINT_2_VOLTS !=
                  BATTERY_CALIBRATION_INPUT_POINT_1_VOLTS,
              "Battery calibration points must have different inputs");
static_assert(LM35_SAMPLE_COUNT >
                  (2U * LM35_TRIM_SAMPLES_PER_SIDE),
              "LM35 trim must retain at least one sample");
static_assert(BATTERY_SAMPLE_COUNT >
                  (2U * BATTERY_TRIM_SAMPLES_PER_SIDE),
              "Battery trim must retain at least one sample");
}  // namespace TowerSensorConfig

struct TowerSensorData {
  // OLED and LoRa v1 orientation. Z is gyro-relative yaw.
  float angleXDegrees;
  float angleYDegrees;
  float angleZDegrees;

  // Structural axes use the mounting frame and the final filtered gravity.
  float structuralRollDegrees;
  float structuralPitchDegrees;
  float structuralTiltDegrees;
  float relativeRollDegrees;
  float relativePitchDegrees;
  float relativeTiltDegrees;

  // Gia toc tuyen tinh da loai gravity, don vi g. Du lieu nay duoc dung de
  // phat hien rung va san sang cho telemetry LoRa sau nay.
  float accelerationXG;
  float accelerationYG;
  float accelerationZG;

  float temperatureCelsius;
  float batteryVoltage;
  float vibrationG;
  bool orientationValid;
  bool temperatureValid;
  bool batteryValid;
  bool vibrating;
  bool structuralTiltValid;
  bool relativeTiltValid;
  bool tiltAlarmActive;

  TowerSensorData()
      : angleXDegrees(NAN),
        angleYDegrees(NAN),
        angleZDegrees(NAN),
        structuralRollDegrees(NAN),
        structuralPitchDegrees(NAN),
        structuralTiltDegrees(NAN),
        relativeRollDegrees(NAN),
        relativePitchDegrees(NAN),
        relativeTiltDegrees(NAN),
        accelerationXG(NAN),
        accelerationYG(NAN),
        accelerationZG(NAN),
        temperatureCelsius(NAN),
        batteryVoltage(NAN),
        vibrationG(0.0F),
        orientationValid(false),
        temperatureValid(false),
        batteryValid(false),
        vibrating(false),
        structuralTiltValid(false),
        relativeTiltValid(false),
        tiltAlarmActive(false) {}
};

// The MPU task publishes snapshots. ADC and battery work stay on the Node loop.
class TowerSensors {
public:
  using BatteryRequestId = uint32_t;
  static constexpr BatteryRequestId INVALID_BATTERY_REQUEST_ID = 0U;

  explicit TowerSensors(TwoWire &mpuWire,
                        uint8_t mpuAddress = 0x68);

  bool begin(int8_t mpuSdaPin, int8_t mpuSclPin, uint8_t lm35Pin,
             uint8_t batteryMeasurePin, uint8_t batteryAdcPin);
  void update(uint32_t now);

  const TowerSensorData &data() const;
  bool isMpuReady() const;
  BatteryRequestId requestBatteryMeasurement(uint32_t now);
  bool isBatteryMeasurementComplete(BatteryRequestId requestId) const;
  bool didBatteryMeasurementSucceed(BatteryRequestId requestId) const;

private:
  static constexpr uint8_t LM35_WINDOW_SIZE =
      TowerSensorConfig::LM35_SAMPLE_COUNT;
  static constexpr uint8_t BATTERY_WINDOW_SIZE =
      TowerSensorConfig::BATTERY_SAMPLE_COUNT;
  static constexpr uint8_t ADC_WINDOW_SIZE =
      LM35_WINDOW_SIZE > BATTERY_WINDOW_SIZE
          ? LM35_WINDOW_SIZE
          : BATTERY_WINDOW_SIZE;

  enum class BatteryState : uint8_t {
    IDLE,
    SETTLING,
    SAMPLING
  };


  nodeimu::MpuSampler _mpu;
  uint8_t _lm35Pin;
  uint8_t _batteryMeasurePin;
  uint8_t _batteryAdcPin;
  bool _mpuReady;
  TowerSensorData _data;
  char _imuCommand[112]{};
  size_t _imuCommandLength = 0;
  bool _imuCommandOverflow = false;
  nodeimu::CommandState _lastImuCommand = nodeimu::CommandState::Idle;
  static constexpr uint8_t kMountLineCount = 4;
  nodeimu::MountReading _mountReading;
  int64_t _mountRequestedUs = 0;
  uint32_t _mountRequestedAt = 0;
  uint8_t _mountLine = kMountLineCount;
  bool _mountTrace = false;

  uint16_t _lm35RawSamples[LM35_WINDOW_SIZE];
  uint16_t _lm35MilliVoltSamples[LM35_WINDOW_SIZE];
  uint8_t _lm35SampleCount;
  uint8_t _lm35WarmupSamplesRemaining;
  bool _temperatureFilterInitialized;

  BatteryState _batteryState;
  uint16_t _batteryRawSamples[BATTERY_WINDOW_SIZE];
  uint16_t _batteryMilliVoltSamples[BATTERY_WINDOW_SIZE];
  uint8_t _batterySampleCount;
  uint8_t _batteryAttemptCount;
  uint8_t _batteryWarmupSamplesRemaining;
  uint16_t _batteryLastAdcMilliVolts;
  bool _batteryFilterInitialized;
  bool _batteryLastRequestSucceeded;
  BatteryRequestId _batteryRequestSequence;
  BatteryRequestId _activeBatteryRequestId;
  BatteryRequestId _completedBatteryRequestId;

  uint32_t _lastLm35SampleAt;
  uint32_t _lastLm35ValidAt;
  uint32_t _lastLm35DiagnosticAt;
  uint32_t _batteryStateStartedAt;
  uint32_t _lastBatteryDiagnosticAt;

  void updateMpu();
  void serviceImuConsole();
  void handleImuCommand();
  void serviceMountTrace(uint32_t now);

  void updateLm35(uint32_t now);
  void processLm35Window(uint32_t now);
  void printLm35Diagnostics(uint32_t now, float averageRaw,
                            float rawMilliVolts,
                            float calibratedMilliVolts,
                            float temperatureCelsius);

  void updateBattery(uint32_t now);
  void startBatteryMeasurement(uint32_t now);
  void sampleBattery(uint32_t now);
  void finishBatteryMeasurement(uint32_t now);
  void abortBatteryMeasurement(uint32_t now);
  void completeBatteryMeasurement(bool success);
  void printBatteryDiagnostics(uint32_t now, float averageRaw,
                               float rawMilliVolts,
                               float dividedVoltage,
                               float calibratedVoltage);

  static float trimmedMean(const uint16_t *values, uint8_t count,
                           uint8_t trimPerSide);
  static void sortAscending(uint16_t *values, uint8_t count);
};

#endif
