#include "MovingAverageFilter.h"
#include <math.h>

namespace imu {

MovingAverageFilter::MovingAverageFilter(size_t window)
    : window_(window > 0 && window <= config::kMovingAverageSize ? window
                                                               : config::kMovingAverageSize) {}

void MovingAverageFilter::reset() {
  index_ = count_ = 0;
  sum_ = 0;
}

float MovingAverageFilter::update(float value) {
  if (!isfinite(value)) return NAN;
  if (count_ == window_) sum_ -= values_[index_];
  else ++count_;
  values_[index_] = value;
  sum_ += value;
  index_ = (index_ + 1) % window_;
  return static_cast<float>(sum_ / count_);
}

} // namespace imu
