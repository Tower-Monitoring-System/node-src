#pragma once
#include "BaselineCapture.h"

namespace nodeimu {
uint32_t baselineFrame(const imu::CalibrationData& calibration);
bool readBaseline(BaselineRecord& record);
bool writeBaseline(const BaselineRecord& record);
bool clearBaseline();
} // namespace nodeimu
