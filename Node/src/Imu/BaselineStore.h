#pragma once
#include "InclinationPipeline/InclinationPipeline.h"

namespace nodeimu {
bool sameAccelerometer(const imu::AccelCalibration& a, const imu::AccelCalibration& b);
bool readBaseline(const imu::CalibrationData& calibration, imu::Baseline& baseline);
bool writeBaseline(const imu::CalibrationData& calibration, const imu::Baseline& baseline);
bool advanceCalibrationRevision();
} // namespace nodeimu
