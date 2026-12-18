#include "Tower_Sensors.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {
constexpr uint32_t kMountTraceIntervalMs = 100;
constexpr imu::tilt::Mounting kMounting{config::kMountingX, config::kMountingY, config::kMountingZ};

int formatMountVector(char* line, size_t capacity, unsigned long sequence, const char* quantity,
                      imu::Vec3 raw, imu::Vec3 calibrated, imu::Vec3 mounted) {
  return snprintf(line, capacity, "[MOUNT %lu] %s r=%.3f/%.3f/%.3f c=%.3f/%.3f/%.3f n=%.3f/%.3f/%.3f\n",
                  sequence, quantity, raw.x, raw.y, raw.z, calibrated.x, calibrated.y, calibrated.z,
                  mounted.x, mounted.y, mounted.z);
}
const char* commandStatus(nodeimu::CommandState state) {
  static constexpr const char* labels[] = {"idle", "rejected", "capturing", "saving",
                                           "saved", "storage error", "unchanged"};
  return labels[static_cast<unsigned>(state)];
}
} // namespace

TowerSensors::TowerSensors(TwoWire &mpuWire, uint8_t mpuAddress)
    : _mpu(mpuWire, mpuAddress),
      _lm35Pin(0),
      _batteryMeasurePin(0),
      _batteryAdcPin(0),
      _mpuReady(false),
      _data(),
      _lm35RawSamples{},
      _lm35MilliVoltSamples{},
      _lm35SampleCount(0),
      _lm35WarmupSamplesRemaining(0),
      _temperatureFilterInitialized(false),
      _batteryState(BatteryState::IDLE),
      _batteryRawSamples{},
      _batteryMilliVoltSamples{},
      _batterySampleCount(0),
      _batteryAttemptCount(0),
      _batteryWarmupSamplesRemaining(0),
      _batteryLastAdcMilliVolts(0),
      _batteryFilterInitialized(false),
      _batteryLastRequestSucceeded(false),
      _batteryRequestSequence(INVALID_BATTERY_REQUEST_ID),
      _activeBatteryRequestId(INVALID_BATTERY_REQUEST_ID),
      _completedBatteryRequestId(INVALID_BATTERY_REQUEST_ID),
      _lastLm35SampleAt(0),
      _lastLm35ValidAt(0),
      _lastLm35DiagnosticAt(0),
      _batteryStateStartedAt(0),
      _lastBatteryDiagnosticAt(0) {}

bool TowerSensors::begin(int8_t mpuSdaPin, int8_t mpuSclPin,
                         uint8_t lm35Pin, uint8_t batteryMeasurePin,
                         uint8_t batteryAdcPin) {
  _lm35Pin = lm35Pin;
  _batteryMeasurePin = batteryMeasurePin;
  _batteryAdcPin = batteryAdcPin;

  // Fail-safe: cau phan ap Battery phai OFF truoc moi thao tac khoi tao khac.
  pinMode(_batteryMeasurePin, OUTPUT);
  digitalWrite(_batteryMeasurePin, LOW);
  pinMode(_batteryAdcPin, INPUT);

  pinMode(_lm35Pin, INPUT);
  analogReadResolution(12);

  // Cau hinh attenuation rieng cho tung channel. Khong dung
  // analogSetAttenuation() toan cuc vi no lam thay doi ca LM35 va Battery moi
  // khi do pin. GPIO4 luon 0 dB, GPIO27 luon 11 dB.
  analogSetPinAttenuation(_lm35Pin, ADC_0db);
  analogSetPinAttenuation(_batteryAdcPin, ADC_11db);
  (void)analogRead(_lm35Pin);
  (void)analogRead(_batteryAdcPin);
  _lm35WarmupSamplesRemaining =
      TowerSensorConfig::LM35_WARMUP_SAMPLE_COUNT;

  const uint32_t now = millis();
  _lastLm35SampleAt = now;
  _lastLm35ValidAt = now;
  _lastLm35DiagnosticAt = now;
  _lastBatteryDiagnosticAt = now;
  return _mpu.begin(mpuSdaPin, mpuSclPin);
}

void TowerSensors::update(uint32_t now) {
  updateMpu();
  updateBattery(now);
  // LM35 va Battery co attenuation rieng tung pin, nen khong can dung LM35
  // trong cua so do Battery. Hai phep doc van dien ra tuan tu trong loop.
  updateLm35(now);
  _mpu.serviceStorage();
  serviceImuConsole();
  serviceMountTrace(now);
}

const TowerSensorData &TowerSensors::data() const { return _data; }

bool TowerSensors::isMpuReady() const { return _mpuReady; }

TowerSensors::BatteryRequestId TowerSensors::requestBatteryMeasurement(
    uint32_t now) {
  if (_batteryState != BatteryState::IDLE) {
    return INVALID_BATTERY_REQUEST_ID;
  }

  ++_batteryRequestSequence;
  if (_batteryRequestSequence == INVALID_BATTERY_REQUEST_ID) {
    ++_batteryRequestSequence;
  }

  _activeBatteryRequestId = _batteryRequestSequence;
  _batteryLastRequestSucceeded = false;
  // Trong luc dang do, khong cho consumer xem gia tri cua chu ky truoc la moi.
  // Dien ap cu van duoc giu noi bo de EMA lien tuc neu phep do nay thanh cong.
  _data.batteryValid = false;
  startBatteryMeasurement(now);
  return _activeBatteryRequestId;
}

bool TowerSensors::isBatteryMeasurementComplete(
    BatteryRequestId requestId) const {
  return requestId != INVALID_BATTERY_REQUEST_ID &&
         requestId == _completedBatteryRequestId;
}

bool TowerSensors::didBatteryMeasurementSucceed(
    BatteryRequestId requestId) const {
  return isBatteryMeasurementComplete(requestId) &&
         _batteryLastRequestSucceeded;
}

void TowerSensors::updateMpu() {
  nodeimu::Snapshot sample;
  const bool fresh = _mpu.snapshot(sample);
  _mpuReady = fresh && sample.connected;
  if (fresh && sample.command != _lastImuCommand) {
    _lastImuCommand = sample.command;
    Serial.printf("[IMU] %s\n", commandStatus(sample.command));
  }
  const auto& tilt = sample.inclination;
  _data.orientationValid = _data.structuralTiltValid = _mpuReady && tilt.valid;
  _data.relativeTiltValid = _data.structuralTiltValid && isfinite(tilt.relative.tilt);

  _data.angleXDegrees = _data.orientationValid ? tilt.absolute.roll : NAN;
  _data.angleYDegrees = _data.orientationValid ? nodeimu::legacyPitch(tilt) : NAN;
  _data.angleZDegrees = _data.orientationValid ? tilt.yawDegrees : NAN;
  _data.structuralRollDegrees = _data.structuralTiltValid ? tilt.absolute.roll : NAN;
  _data.structuralPitchDegrees = _data.structuralTiltValid ? tilt.absolute.pitch : NAN;
  _data.structuralTiltDegrees = _data.structuralTiltValid ? tilt.absolute.tilt : NAN;
  _data.relativeRollDegrees = _data.relativeTiltValid ? tilt.relative.roll : NAN;
  _data.relativePitchDegrees = _data.relativeTiltValid ? tilt.relative.pitch : NAN;
  _data.relativeTiltDegrees = _data.relativeTiltValid ? tilt.relative.tilt : NAN;
  _data.accelerationXG = _mpuReady ? tilt.linearAcceleration.x : NAN;
  _data.accelerationYG = _mpuReady ? tilt.linearAcceleration.y : NAN;
  _data.accelerationZG = _mpuReady ? tilt.linearAcceleration.z : NAN;
  _data.vibrationG = _mpuReady ? tilt.vibrationG : NAN;
  _data.vibrating = _mpuReady && tilt.vibrating;
  if (fresh && tilt.alarm != _data.tiltAlarmActive) {
    _data.tiltAlarmActive = tilt.alarm;
    Serial.println(tilt.alarm ? "[TILT] ALARM CONFIRMED" : "[TILT] Alarm cleared");
  }
}

void TowerSensors::serviceImuConsole() {
  for (unsigned i = 0; i < 32 && Serial.available() > 0; ++i) {
    const int c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      if (_imuCommandLength && !_imuCommandOverflow) {
        _imuCommand[_imuCommandLength] = 0;
        handleImuCommand();
      }
      _imuCommandLength = 0;
      _imuCommandOverflow = false;
    } else if (c >= 0 && !_imuCommandOverflow) {
      if (_imuCommandLength + 1 < sizeof(_imuCommand)) _imuCommand[_imuCommandLength++] = char(c);
      else _imuCommandOverflow = true;
    }
  }
}

void TowerSensors::handleImuCommand() {
  if (strcmp(_imuCommand, "IMU STATUS") == 0) {
    nodeimu::Snapshot sample;
    if (!_mpu.snapshot(sample)) {
      Serial.println("[IMU] No fresh snapshot");
      return;
    }
    Serial.printf("[IMU] device=%s accel=%s gyro=%s gyroState=%u sample=%u stage=%u state=%u "
                  "baseline=%s capture=%u/%u operation=%s skipped=%lu\n",
                  sample.connected ? "connected" : "offline",
                  sample.accelConfirmed ? "confirmed" : "uncalibrated",
                  sample.gyroConfirmed ? "confirmed" : "unconfirmed",
                  unsigned(sample.calibration), unsigned(sample.sampleStatus), unsigned(nodeimu::kProductionStage),
                  unsigned(sample.inclination.state), sample.inclination.baselineValid ? "commissioned" : "missing",
                  unsigned(sample.capture.accepted), unsigned(config::kBaselineCaptureSamples),
                  commandStatus(sample.command),
                  static_cast<unsigned long>(sample.skippedSlots));
  } else if (strcmp(_imuCommand, "IMU MOUNT ON") == 0) {
    _mountTrace = true;
    _mountLine = kMountLineCount;
    _mountRequestedUs = _mpu.requestMountReading();
    _mountRequestedAt = millis();
  } else if (strcmp(_imuCommand, "IMU MOUNT OFF") == 0) {
    _mountTrace = false;
  } else if (strcmp(_imuCommand, "IMU BASELINE") == 0) {
    Serial.println(_mpu.requestBaseline() ? "[IMU] Baseline request queued" : "[IMU] Baseline unavailable or busy");
  } else if (strncmp(_imuCommand, "IMU ACC ", 8) == 0) {
    imu::AccelCalibration a;
    char extra;
    const int fields = sscanf(_imuCommand + 8, "%f %f %f %f %f %f %c", &a.offsetG.x, &a.offsetG.y,
                              &a.offsetG.z, &a.scale.x, &a.scale.y, &a.scale.z, &extra);
    Serial.println(fields == 6 && _mpu.requestAccelerometer(a) ? "[IMU] Calibration request queued" :
                   "[IMU] Calibration invalid or busy");
  }
}

void TowerSensors::serviceMountTrace(uint32_t now) {
  if (!_mountTrace) return;
  if (_mountLine == kMountLineCount) {
    if (_mpu.takeMountReading(_mountReading) && _mountReading.sample.timeUs >= _mountRequestedUs) {
      _mountLine = 0;
    } else {
      if (static_cast<int32_t>(now - _mountRequestedAt) >= static_cast<int32_t>(kMountTraceIntervalMs)) {
        _mountRequestedUs = _mpu.requestMountReading();
        _mountRequestedAt = now;
      }
      return;
    }
  }

  // Write complete lines only when the UART has space, so telemetry cannot stall the Node loop.
  const int space = Serial.availableForWrite();
  if (space < 112) return;
  const auto& reading = _mountReading;
  const auto& sample = reading.sample;
  const auto& cal = reading.calibration;
  const auto seq = static_cast<unsigned long>(sample.sequence);
  const imu::Vec3 missing{NAN, NAN, NAN};
  const bool accelValid = imu::hasAcceleration(sample.status);
  const bool gyroValid = sample.status == imu::SampleStatus::Valid;
  const bool registersRead = accelValid || sample.status == imu::SampleStatus::Saturated;

  char line[128];
  int length = 0;
  switch (_mountLine) {
    case 0:
      length = snprintf(line, sizeof(line), "[MOUNT %lu] us=%lld map=%+d/%+d/%+d st=%u ac=%u gc=%u base=%u\n",
                        seq, static_cast<long long>(sample.timeUs), int(kMounting.x), int(kMounting.y),
                        int(kMounting.z), unsigned(sample.status), unsigned(cal.accelConfirmed),
                        unsigned(cal.gyroConfirmed), unsigned(reading.baselineValid));
      break;
    case 1: {
      const auto sensor = accelValid ? cal.accel.apply(sample.accelerationG) : missing;
      length = formatMountVector(line, sizeof(line), seq, "A[g]", registersRead ? sample.accelerationG : missing,
                                 sensor, kMounting.apply(sensor));
      break;
    }
    case 2: {
      const imu::Vec3 raw = registersRead ? sample.gyroDps : missing;
      const imu::Vec3 bias = cal.gyroConfirmed ? cal.gyroBiasDps : imu::Vec3{};
      const imu::Vec3 sensor = gyroValid ? imu::Vec3{raw.x - bias.x, raw.y - bias.y, raw.z - bias.z} : missing;
      length = formatMountVector(line, sizeof(line), seq, "G[dps]", raw, sensor, kMounting.apply(sensor));
      break;
    }
    default:
      length = snprintf(line, sizeof(line), "[MOUNT %lu] deg abs=%.4f/%.4f/%.4f rel=%.4f/%.4f/%.4f\n",
                        seq, reading.absolute.roll, reading.absolute.pitch, reading.absolute.tilt,
                        reading.relative.roll, reading.relative.pitch, reading.relative.tilt);
      break;
  }
  if (length > 0 && static_cast<size_t>(length) < sizeof(line)) {
    if (length > space) return;
    Serial.write(reinterpret_cast<const uint8_t*>(line), static_cast<size_t>(length));
  }
  ++_mountLine;
}

void TowerSensors::updateLm35(uint32_t now) {
  if (now - _lastLm35SampleAt <
      TowerSensorConfig::LM35_SAMPLE_INTERVAL_MS) {
    return;
  }
  _lastLm35SampleAt = now;

  const uint16_t raw = analogRead(_lm35Pin);
  const uint32_t milliVolts = analogReadMilliVolts(_lm35Pin);

  // Sau moi lan chuyen attenuation, bo cac conversion dau de sample-and-hold
  // cua ADC2 nap lai theo nguon LM35 tro khang cao hon.
  if (_lm35WarmupSamplesRemaining > 0U) {
    --_lm35WarmupSamplesRemaining;
  } else if (raw <= 4095U &&
             milliVolts <= TowerSensorConfig::LM35_ADC_MAX_VALID_MV) {
    _lm35RawSamples[_lm35SampleCount] = raw;
    _lm35MilliVoltSamples[_lm35SampleCount] =
        static_cast<uint16_t>(milliVolts);
    ++_lm35SampleCount;
    if (_lm35SampleCount >= LM35_WINDOW_SIZE) {
      processLm35Window(now);
      _lm35SampleCount = 0;
    }
  }

  if (now - _lastLm35ValidAt >=
      TowerSensorConfig::LM35_INVALID_TIMEOUT_MS) {
    _data.temperatureValid = false;
    _data.temperatureCelsius = NAN;
    _lm35SampleCount = 0;
    _temperatureFilterInitialized = false;
  }
}

void TowerSensors::processLm35Window(uint32_t now) {
  const float averageRaw = trimmedMean(
      _lm35RawSamples, LM35_WINDOW_SIZE,
      TowerSensorConfig::LM35_TRIM_SAMPLES_PER_SIDE);
  const float averageMilliVolts = trimmedMean(
      _lm35MilliVoltSamples, LM35_WINDOW_SIZE,
      TowerSensorConfig::LM35_TRIM_SAMPLES_PER_SIDE);
  const float calibratedMilliVolts =
      (averageMilliVolts * TowerSensorConfig::LM35_CALIBRATION_GAIN) +
      TowerSensorConfig::LM35_CALIBRATION_OFFSET_MV;
  const float measuredTemperature =
      calibratedMilliVolts / TowerSensorConfig::LM35_MV_PER_DEGREE_C;

  if (!isfinite(calibratedMilliVolts) || calibratedMilliVolts < 0.0F ||
      calibratedMilliVolts >
          TowerSensorConfig::LM35_ADC_MAX_VALID_MV ||
      !isfinite(measuredTemperature)) {
    return;
  }

  if (!_temperatureFilterInitialized) {
    _data.temperatureCelsius = measuredTemperature;
    _temperatureFilterInitialized = true;
  } else {
    _data.temperatureCelsius +=
        TowerSensorConfig::LM35_FILTER_ALPHA *
        (measuredTemperature - _data.temperatureCelsius);
  }

  _data.temperatureValid = true;
  _lastLm35ValidAt = now;
  printLm35Diagnostics(now, averageRaw, averageMilliVolts,
                       calibratedMilliVolts, _data.temperatureCelsius);
}

void TowerSensors::printLm35Diagnostics(
    uint32_t now, float averageRaw, float rawMilliVolts,
    float calibratedMilliVolts, float temperatureCelsius) {
  if (!TowerSensorConfig::ADC_DIAGNOSTICS_ENABLED ||
      now - _lastLm35DiagnosticAt <
          TowerSensorConfig::ADC_DIAGNOSTIC_INTERVAL_MS) {
    return;
  }
  _lastLm35DiagnosticAt = now;

  Serial.print("[ADC][LM35] raw=");
  Serial.print(averageRaw, 1);
  Serial.print(", adc=");
  Serial.print(rawMilliVolts, 1);
  Serial.print(" mV, calibrated=");
  Serial.print(calibratedMilliVolts, 1);
  Serial.print(" mV, temp=");
  Serial.print(temperatureCelsius, 2);
  Serial.println(" C");
}

void TowerSensors::updateBattery(uint32_t now) {
  if (_batteryState != BatteryState::IDLE &&
      now - _batteryStateStartedAt >=
          TowerSensorConfig::BATTERY_MEASUREMENT_TIMEOUT_MS) {
    abortBatteryMeasurement(now);
    return;
  }

  switch (_batteryState) {
    case BatteryState::IDLE:
      // Battery chi duoc kich hoat boi requestBatteryMeasurement() cua chu ky
      // telemetry. Khong ton tai timer Battery doc lap.
      break;

    case BatteryState::SETTLING:
      if (now - _batteryStateStartedAt >=
          TowerSensorConfig::BATTERY_SETTLING_TIME_MS) {
        _batteryState = BatteryState::SAMPLING;
        sampleBattery(now);
      }
      break;

    case BatteryState::SAMPLING:
      sampleBattery(now);
      break;
  }
}

void TowerSensors::startBatteryMeasurement(uint32_t now) {
  _batterySampleCount = 0;
  _batteryAttemptCount = 0;
  _batteryLastAdcMilliVolts = 0;
  _batteryWarmupSamplesRemaining =
      TowerSensorConfig::BATTERY_WARMUP_SAMPLE_COUNT;
  _batteryStateStartedAt = now;
  _batteryState = BatteryState::SETTLING;
  digitalWrite(_batteryMeasurePin, HIGH);
}

void TowerSensors::sampleBattery(uint32_t now) {
  uint8_t readsThisUpdate = 0;
  while (readsThisUpdate < TowerSensorConfig::BATTERY_SAMPLES_PER_UPDATE &&
         _batterySampleCount < TowerSensorConfig::BATTERY_SAMPLE_COUNT &&
         _batteryAttemptCount <
             TowerSensorConfig::BATTERY_MAX_SAMPLE_ATTEMPTS) {
    const uint16_t raw = analogRead(_batteryAdcPin);
    const uint32_t milliVolts = analogReadMilliVolts(_batteryAdcPin);
    _batteryLastAdcMilliVolts = static_cast<uint16_t>(
        min(milliVolts, static_cast<uint32_t>(UINT16_MAX)));
    ++readsThisUpdate;

    if (_batteryWarmupSamplesRemaining > 0U) {
      --_batteryWarmupSamplesRemaining;
      continue;
    }

    ++_batteryAttemptCount;
    if (raw <= 4095U &&
        milliVolts >= TowerSensorConfig::BATTERY_ADC_MIN_VALID_MV &&
        milliVolts <= TowerSensorConfig::BATTERY_ADC_MAX_VALID_MV) {
      _batteryRawSamples[_batterySampleCount] = raw;
      _batteryMilliVoltSamples[_batterySampleCount] =
          static_cast<uint16_t>(milliVolts);
      ++_batterySampleCount;
    }
  }

  if (_batterySampleCount >= TowerSensorConfig::BATTERY_SAMPLE_COUNT ||
      _batteryAttemptCount >=
          TowerSensorConfig::BATTERY_MAX_SAMPLE_ATTEMPTS) {
    finishBatteryMeasurement(now);
  }
}

void TowerSensors::finishBatteryMeasurement(uint32_t now) {
  // Tat cau phan ap truoc khi xu ly so lieu de bao dam thoi gian ON ngan nhat.
  digitalWrite(_batteryMeasurePin, LOW);
  _batteryState = BatteryState::IDLE;

  if (_batterySampleCount <
      TowerSensorConfig::BATTERY_MIN_VALID_SAMPLES) {
    if (TowerSensorConfig::ADC_DIAGNOSTICS_ENABLED) {
      Serial.print("[ADC][BAT] invalid samples=");
      Serial.print(_batterySampleCount);
      Serial.print('/');
      Serial.print(_batteryAttemptCount);
      Serial.print(", last=");
      Serial.print(_batteryLastAdcMilliVolts);
      Serial.println(" mV");
    }
    completeBatteryMeasurement(false);
    return;
  }

  uint8_t trim = TowerSensorConfig::BATTERY_TRIM_SAMPLES_PER_SIDE;
  if (static_cast<uint16_t>(trim) * 2U >= _batterySampleCount) {
    trim = 0;
  }
  const float averageRaw =
      trimmedMean(_batteryRawSamples, _batterySampleCount, trim);
  const float averageMilliVolts = trimmedMean(
      _batteryMilliVoltSamples, _batterySampleCount, trim);
  const float dividedVoltage =
      (averageMilliVolts * 0.001F) *
      TowerSensorConfig::BATTERY_DIVIDER_RATIO;
  const float calibratedVoltage =
      (dividedVoltage * TowerSensorConfig::BATTERY_CALIBRATION_GAIN) +
      TowerSensorConfig::BATTERY_CALIBRATION_OFFSET_VOLTS;

  printBatteryDiagnostics(now, averageRaw, averageMilliVolts,
                          dividedVoltage, calibratedVoltage);

  if (!isfinite(calibratedVoltage) ||
      calibratedVoltage < TowerSensorConfig::BATTERY_MIN_VALID_VOLTS ||
      calibratedVoltage > TowerSensorConfig::BATTERY_MAX_VALID_VOLTS) {
    completeBatteryMeasurement(false);
    return;
  }

  if (!_batteryFilterInitialized) {
    _data.batteryVoltage = calibratedVoltage;
    _batteryFilterInitialized = true;
  } else {
    _data.batteryVoltage +=
        TowerSensorConfig::BATTERY_FILTER_ALPHA *
        (calibratedVoltage - _data.batteryVoltage);
  }

  _data.batteryValid = true;
  completeBatteryMeasurement(true);
}

void TowerSensors::abortBatteryMeasurement(uint32_t now) {
  (void)now;
  digitalWrite(_batteryMeasurePin, LOW);
  _batteryState = BatteryState::IDLE;
  _batterySampleCount = 0;
  _batteryAttemptCount = 0;
  completeBatteryMeasurement(false);
  if (TowerSensorConfig::ADC_DIAGNOSTICS_ENABLED) {
    Serial.println("[ADC][BAT] timeout; divider forced OFF");
  }
}

void TowerSensors::completeBatteryMeasurement(bool success) {
  // Fail-safe cuoi cung cho moi duong thoat, ke ca mau ADC loi va timeout.
  digitalWrite(_batteryMeasurePin, LOW);
  _batteryState = BatteryState::IDLE;
  _batteryLastRequestSucceeded = success;
  _completedBatteryRequestId = _activeBatteryRequestId;

  if (!success) {
    _data.batteryVoltage = NAN;
    _data.batteryValid = false;
    _batteryFilterInitialized = false;
  }
}

void TowerSensors::printBatteryDiagnostics(
    uint32_t now, float averageRaw, float rawMilliVolts,
    float dividedVoltage, float calibratedVoltage) {
  if (!TowerSensorConfig::ADC_DIAGNOSTICS_ENABLED ||
      now - _lastBatteryDiagnosticAt <
          TowerSensorConfig::ADC_DIAGNOSTIC_INTERVAL_MS) {
    return;
  }
  _lastBatteryDiagnosticAt = now;

  Serial.print("[ADC][BAT] raw=");
  Serial.print(averageRaw, 1);
  Serial.print(", adc=");
  Serial.print(rawMilliVolts, 1);
  Serial.print(" mV, divider=");
  Serial.print(dividedVoltage, 3);
  Serial.print(" V, calibrated=");
  Serial.print(calibratedVoltage, 3);
  Serial.println(" V");
}

float TowerSensors::trimmedMean(const uint16_t *values, uint8_t count,
                                uint8_t trimPerSide) {
  if (count == 0U || count > ADC_WINDOW_SIZE) {
    return NAN;
  }

  uint16_t sorted[ADC_WINDOW_SIZE];
  memcpy(sorted, values, count * sizeof(values[0]));
  sortAscending(sorted, count);

  if (static_cast<uint16_t>(trimPerSide) * 2U >= count) {
    trimPerSide = 0;
  }
  const uint8_t last = count - trimPerSide;
  uint32_t sum = 0;
  for (uint8_t index = trimPerSide; index < last; ++index) {
    sum += sorted[index];
  }
  return static_cast<float>(sum) /
         static_cast<float>(last - trimPerSide);
}

void TowerSensors::sortAscending(uint16_t *values, uint8_t count) {
  for (uint8_t index = 1; index < count; ++index) {
    const uint16_t value = values[index];
    int8_t position = static_cast<int8_t>(index) - 1;
    while (position >= 0 && values[position] > value) {
      values[position + 1] = values[position];
      --position;
    }
    values[position + 1] = value;
  }
}
