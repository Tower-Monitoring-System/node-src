#pragma once
#include <stdint.h>
#include <math.h>

namespace imu {

class SignalStatistics {
 public:
  void add(double sample, double seconds = NAN, double reference = NAN);
  uint64_t count() const { return count_; }
  uint64_t referenceCount() const { return referenceCount_; }
  double mean() const { return count_ ? mean_ : NAN; }
  double min() const { return count_ ? min_ : NAN; }
  double max() const { return count_ ? max_ : NAN; }
  double peakToPeak() const { return max() - min(); }
  double standardDeviation() const;
  double rms() const;
  double mae() const;
  double rmse() const;
  double meanError() const { return referenceCount_ ? meanError_ : NAN; }
  double maxAbsoluteError() const { return referenceCount_ ? maxError_ : NAN; }
  double driftPerHour() const;

 private:
  uint64_t count_ = 0, referenceCount_ = 0, timeCount_ = 0;
  double mean_ = 0, m2_ = 0, min_ = 0, max_ = 0;
  double absError_ = 0, squaredError_ = 0, meanError_ = 0, maxError_ = 0;
  double meanTime_ = 0, meanTimedValue_ = 0, m2Time_ = 0, timeCovariance_ = 0;
};

class JitterHistogram {
 public:
  void add(uint32_t errorUs);
  uint32_t percentile(uint8_t percent) const;

 private:
  static constexpr uint32_t kBinUs = 100, kBins = 201;
  uint64_t bins_[kBins]{};
  uint64_t count_ = 0;
  uint32_t maximum_ = 0;
};

} // namespace imu
