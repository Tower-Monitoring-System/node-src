#pragma once
#include "SensorCalibration.h"

namespace imu {
bool readCalibration(CalibrationData& data);
bool writeCalibration(const CalibrationData& data);
bool readTemperatureProfile(uint32_t frame, TemperatureProfile& profile);
bool writeTemperatureProfile(uint32_t frame, const TemperatureProfile& profile);
bool clearTemperatureProfile();
} // namespace imu
