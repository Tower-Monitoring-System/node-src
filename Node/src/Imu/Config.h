#pragma once
#include <float.h>
#include <stddef.h>
#include <stdint.h>

namespace config {
constexpr uint32_t kSampleIntervalUs = 20000;
constexpr int64_t kMaxFusionGapUs = 55000;
constexpr uint32_t kI2cHz = 400000;
constexpr uint16_t kI2cTimeoutMs = 4;
constexpr int64_t kReconnectUs = 1000000;
constexpr int64_t kSnapshotMaxAgeUs = 100000;
constexpr uint8_t kDlpf = 4;
constexpr float kComplementaryAlpha = 0.98f;
struct KalmanParameters {
  float q, r; // Unit gravity tangent variance. Q is per nominal sample period.
  constexpr bool valid() const { return q >= 0 && q <= FLT_MAX && r > 0 && r <= FLT_MAX; }
};
constexpr KalmanParameters gravityNoiseFromDegrees(float q, float r) {
  constexpr float kDeg2ToRad2 = 0.0003046174197867086f;
  return {q * kDeg2ToRad2, r * kDeg2ToRad2};
}
constexpr KalmanParameters kStandaloneGravityKalman = gravityNoiseFromDegrees(0.001f, 0.03f);
constexpr size_t kMovingAverageSize = 10;
constexpr float kMovingAverageMinResultant = 0.10f;
constexpr float kGravityToleranceG = 0.10f;
constexpr int8_t kMountingX = 1, kMountingY = 2, kMountingZ = 3;

// Set these only from an independent six-face calibration of this sensor.
constexpr float kAccelOffsetG[3] = {0, 0, 0};
constexpr float kAccelCorrection[3] = {1, 1, 1};
constexpr unsigned kCalibrationSamples = 2000;
constexpr int64_t kCalibrationTimeoutUs = 120000000;
constexpr unsigned kCalibrationMotionWindow = 50;
constexpr int64_t kCalibrationMaxGapUs = 80000;
constexpr unsigned kCalibrationMaxMissesPerWindow = 5;
constexpr float kCalibrationGravityToleranceG = 0.12f;
constexpr float kCalibrationMaxBiasDps = 25.0f;
constexpr float kCalibrationGyroChangeDps = 2.0f;
constexpr float kCalibrationGravityChange = 0.04f;
constexpr float kLevelReferenceChord = 0.174f;
constexpr float kCalibrationAccelSdG = 0.008f, kCalibrationGyroSdDps = 0.20f;
constexpr unsigned kBaselineCaptureSamples = 250;
constexpr float kBaselineGravityChange = 0.0105f;
constexpr float kBaselineRateDps = 0.8f;

static_assert(kStandaloneGravityKalman.valid(), "Invalid Kalman Q/R");
} // namespace config
