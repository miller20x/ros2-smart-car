#ifndef CHASSIS_BRINGUP_QUATERNION_SOLUTION_HPP_
#define CHASSIS_BRINGUP_QUATERNION_SOLUTION_HPP_

#include "geometry_msgs/msg/quaternion.hpp"

namespace chassis_bringup
{

class MahonyFilter
{
public:
  MahonyFilter(float sampling_freq = 20.0f, float two_kp = 1.0f, float two_ki = 0.0f);

  void update(
    float gx, float gy, float gz,
    float ax, float ay, float az,
    geometry_msgs::msg::Quaternion & orientation);

private:
  static float invSqrt(float number);

  float sampling_freq_;
  float two_kp_;
  float two_ki_;
  float q0_, q1_, q2_, q3_;
  float integral_fbx_, integral_fby_, integral_fbz_;
};

}  // namespace chassis_bringup

#endif  // CHASSIS_BRINGUP_QUATERNION_SOLUTION_HPP_
