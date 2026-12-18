#pragma once
#include "../Config.h"

namespace imu {

class MovingAverageFilter {
 public:
  explicit MovingAverageFilter(size_t window = config::kMovingAverageSize);
  void reset();
  float update(float value);
  bool ready() const { return count_ == window_; }

 private:
  float values_[config::kMovingAverageSize]{};
  size_t window_, index_ = 0, count_ = 0;
  double sum_ = 0;
};

} // namespace imu
