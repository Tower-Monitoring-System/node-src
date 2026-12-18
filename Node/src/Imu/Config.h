#pragma once

#include <float.h>
#include <stddef.h>
#include <stdint.h>

namespace config {

constexpr int kSda = 18, kScl = 19;
constexpr uint8_t kMpuAddress = 0; // Detect 0x68 then 0x69. Set an explicit address if both are wired.
constexpr uint32_t kI2cHz = 400000; // Use 100000 for a slower communication test.
constexpr uint16_t kI2cTimeoutMs = 4;
constexpr uint8_t kDlpf = 4;
constexpr uint32_t kSampleIntervalUs = 20000;
constexpr float kSampleRateHz = 1000000.0f / kSampleIntervalUs;
constexpr int64_t kMaxFusionGapUs = 55000;
constexpr float kComplementaryAlpha = 0.98f;
struct KalmanParameters {
  float q, r; // Unit gravity tangent variance. Q is per nominal sample period.
  constexpr bool valid() const { return q >= 0 && q <= FLT_MAX && r > 0 && r <= FLT_MAX; }
};
constexpr KalmanParameters gravityNoiseFromDegrees(float q, float r) {
  // A small angular displacement in radians equals its unit-sphere tangent displacement.
  constexpr float kDeg2ToRad2 = 0.0003046174197867086f;
  return {q * kDeg2ToRad2, r * kDeg2ToRad2};
}
constexpr KalmanParameters kStandaloneGravityKalman = gravityNoiseFromDegrees(0.001f, 0.03f);
constexpr KalmanParameters kHybridGravityKalman = kStandaloneGravityKalman;
constexpr size_t kMovingAverageSize = 10;
constexpr float kMovingAverageMinResultant = 0.10f;
constexpr float kAlertThresholdDeg = 0.30f;
constexpr float kGravityToleranceG = 0.10f;
// Signed sensor axes expressed in enclosure X, Y, Z. Verify on the assembled Node.
constexpr int8_t kMountingX = 1, kMountingY = -2, kMountingZ = -3;
constexpr unsigned kCalibrationSamples = 2000;
constexpr int64_t kCalibrationTimeoutUs = 120000000;
constexpr unsigned kCalibrationMotionWindow = 50;
constexpr int64_t kCalibrationMaxGapUs = 80000;
constexpr unsigned kCalibrationMaxMissesPerWindow = 5;
constexpr float kCalibrationGravityToleranceG = 0.12f;
constexpr float kCalibrationMaxBiasDps = 25.0f;
constexpr float kCalibrationGyroChangeDps = 2.0f;
constexpr float kCalibrationGravityChange = 0.04f;
constexpr float kCalibrationReferenceC = 25.0f;
constexpr float kLevelReferenceChord = 0.174f; // About 10 degrees as a fixture sanity check.
constexpr float kCalibrationAccelSdG = 0.008f, kCalibrationGyroSdDps = 0.20f;
constexpr unsigned kBaselineStableSamples = 15;
constexpr uint32_t kBaselineCaptureSamples = 250;
constexpr uint32_t kBaselineCaptureTimeoutMs = 15000;
constexpr int64_t kBaselineMaxUnobservedUs = 500000;
constexpr float kBaselineGravityChange = 0.0105f;
constexpr float kBaselineRateDps = 0.8f;
constexpr int64_t kReconnectUs = 1000000;
constexpr int64_t kSnapshotMaxAgeUs = 400000;

} // namespace config
