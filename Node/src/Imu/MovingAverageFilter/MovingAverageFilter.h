#pragma once
#include "../Config.h"
#include "../ImuTypes.h"

namespace imu {

class MovingAverageFilter {
 public:
  void reset();
  Vec3 update(Vec3 gravity);
  bool ready() const { return count_ == config::kMovingAverageSize; }

 private:
  Vec3 values_[config::kMovingAverageSize]{};
  size_t index_ = 0, count_ = 0;
  double sumX_ = 0, sumY_ = 0, sumZ_ = 0;
};

} // namespace imu
