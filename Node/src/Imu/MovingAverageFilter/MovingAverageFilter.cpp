#include "MovingAverageFilter.h"

namespace imu {

void MovingAverageFilter::reset() {
  index_ = count_ = 0;
  sumX_ = sumY_ = sumZ_ = 0;
}

Vec3 MovingAverageFilter::update(Vec3 gravity) {
  if (!finite(gravity)) return {};
  auto& slot = values_[index_];
  if (ready()) {
    sumX_ -= slot.x;
    sumY_ -= slot.y;
    sumZ_ -= slot.z;
  } else {
    ++count_;
  }
  slot = gravity;
  sumX_ += gravity.x;
  sumY_ += gravity.y;
  sumZ_ += gravity.z;
  if (++index_ == config::kMovingAverageSize) index_ = 0;
  if (!ready()) return {};
  constexpr double invWindow = 1.0 / config::kMovingAverageSize;
  return {float(sumX_ * invWindow), float(sumY_ * invWindow), float(sumZ_ * invWindow)};
}

} // namespace imu
