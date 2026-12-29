#include "chassis_bringup/Quaternion_Solution.hpp"

#include <cmath>
#include <cstring>

namespace chassis_bringup
{

MahonyFilter::MahonyFilter(float sampling_freq, float two_kp, float two_ki)
: sampling_freq_(sampling_freq),
  two_kp_(two_kp),
  two_ki_(two_ki),
  q0_(1.0f),
  q1_(0.0f),
  q2_(0.0f),
  q3_(0.0f),
  integral_fbx_(0.0f),
  integral_fby_(0.0f),
  integral_fbz_(0.0f)
{
}

float MahonyFilter::invSqrt(float number)
{
  if (number <= 0.0f) {
    return 0.0f;
  }
  return 1.0f / std::sqrt(number);
}

void MahonyFilter::update(
  float gx, float gy, float gz,
  float ax, float ay, float az,
  geometry_msgs::msg::Quaternion & orientation)
{
  float recip_norm;
  float halfvx, halfvy, halfvz;
  float halfex, halfey, halfez;
  float qa, qb, qc;

  if (!((ax == 0.0f) && (ay == 0.0f) && (az == 0.0f))) {
    recip_norm = invSqrt(ax * ax + ay * ay + az * az);
    ax *= recip_norm;
    ay *= recip_norm;
    az *= recip_norm;

    halfvx = q1_ * q3_ - q0_ * q2_;
    halfvy = q0_ * q1_ + q2_ * q3_;
    halfvz = q0_ * q0_ - 0.5f + q3_ * q3_;

    halfex = (ay * halfvz - az * halfvy);
    halfey = (az * halfvx - ax * halfvz);
    halfez = (ax * halfvy - ay * halfvx);

    if (two_ki_ > 0.0f) {
      integral_fbx_ += two_ki_ * halfex * (1.0f / sampling_freq_);
      integral_fby_ += two_ki_ * halfey * (1.0f / sampling_freq_);
      integral_fbz_ += two_ki_ * halfez * (1.0f / sampling_freq_);
      gx += integral_fbx_;
      gy += integral_fby_;
      gz += integral_fbz_;
    } else {
      integral_fbx_ = 0.0f;
      integral_fby_ = 0.0f;
      integral_fbz_ = 0.0f;
    }

    gx += two_kp_ * halfex;
    gy += two_kp_ * halfey;
    gz += two_kp_ * halfez;
  }

  const float half_dt = 0.5f * (1.0f / sampling_freq_);
  gx *= half_dt;
  gy *= half_dt;
  gz *= half_dt;

  qa = q0_;
  qb = q1_;
  qc = q2_;
  q0_ += (-qb * gx - qc * gy - q3_ * gz);
  q1_ += (qa * gx + qc * gz - q3_ * gy);
  q2_ += (qa * gy - qb * gz + q3_ * gx);
  q3_ += (qa * gz + qb * gy - qc * gx);

  recip_norm = invSqrt(q0_ * q0_ + q1_ * q1_ + q2_ * q2_ + q3_ * q3_);
  if (recip_norm > 0.0f) {
    q0_ *= recip_norm;
    q1_ *= recip_norm;
    q2_ *= recip_norm;
    q3_ *= recip_norm;
  }

  orientation.w = q0_;
  orientation.x = q1_;
  orientation.y = q2_;
  orientation.z = q3_;
}

}  // namespace chassis_bringup
