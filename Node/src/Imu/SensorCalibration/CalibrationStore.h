#pragma once
#include "SensorCalibration.h"

namespace imu {
bool readCalibration(CalibrationData& data);
bool writeCalibration(const CalibrationData& data);
} // namespace imu
