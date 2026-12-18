#pragma once
#include "../ImuTypes.h"
namespace imu {

class ComplementaryFilter {
 public:
  explicit ComplementaryFilter(float alpha);
  bool configure(float alpha);
  void reset();
  Vec3 update(Vec3 accelerationDirection, Vec3 gyroDps, float dtSeconds);

 private:
  float alpha_;
  Vec3 gravity_;
};

} // namespace imu
