#pragma once
#include "InclinationPipeline/InclinationPipeline.h"

namespace nodeimu {
// Provisional choice for static measurements until paired field results identify a mode.
constexpr imu::Stage kProductionStage = imu::StandaloneKalman;
static_assert(kProductionStage < imu::StageCount, "Invalid production inclination stage");
constexpr int64_t kSnapshotMaxAgeUs = 100000;
} // namespace nodeimu
