#include "SignalStatistics.h"

namespace imu {

void SignalStatistics::add(double sample, double seconds, double reference) {
  if (!isfinite(sample)) return;
  if (!count_) min_ = max_ = sample;
  min_ = fmin(min_, sample);
  max_ = fmax(max_, sample);
  const double delta = sample - mean_;
  mean_ += delta / ++count_;
  m2_ += delta * (sample - mean_);

  if (isfinite(reference)) {
    const double error = sample - reference;
    if (isfinite(error) && isfinite(error * error)) {
      absError_ += fabs(error);
      squaredError_ += error * error;
      meanError_ += (error - meanError_) / ++referenceCount_;
      maxError_ = fmax(maxError_, fabs(error));
    }
  }
  if (isfinite(seconds)) {
    ++timeCount_;
    const double dt = seconds - meanTime_;
    meanTime_ += dt / timeCount_;
    meanTimedValue_ += (sample - meanTimedValue_) / timeCount_;
    m2Time_ += dt * (seconds - meanTime_);
    timeCovariance_ += dt * (sample - meanTimedValue_);
  }
}

double SignalStatistics::standardDeviation() const {
  return count_ > 1 ? sqrt(fmax(0.0, m2_ / (count_ - 1))) : NAN;
}

double SignalStatistics::rms() const {
  return count_ ? sqrt(fmax(0.0, m2_ / count_ + mean_ * mean_)) : NAN;
}

double SignalStatistics::mae() const {
  return referenceCount_ ? absError_ / referenceCount_ : NAN;
}

double SignalStatistics::rmse() const {
  return referenceCount_ ? sqrt(squaredError_ / referenceCount_) : NAN;
}

double SignalStatistics::driftPerHour() const {
  return m2Time_ > 0 ? 3600.0 * timeCovariance_ / m2Time_ : NAN;
}

void JitterHistogram::add(uint32_t errorUs) {
  uint32_t bin = errorUs / kBinUs;
  if (bin >= kBins) bin = kBins - 1;
  if (errorUs > maximum_) maximum_ = errorUs;
  ++bins_[bin];
  ++count_;
}

uint32_t JitterHistogram::percentile(uint8_t percent) const {
  if (!count_ || !percent || percent > 100) return 0;
  const uint64_t rank = (count_ * percent + 99) / 100;
  uint64_t seen = 0;
  for (uint32_t i = 0; i < kBins - 1; ++i) {
    seen += bins_[i];
    if (seen >= rank) return (i + 1) * kBinUs - 1;
  }
  return maximum_;
}

} // namespace imu
