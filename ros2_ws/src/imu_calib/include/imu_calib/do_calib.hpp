#ifndef IMU_CALIB_DO_CALIB_HPP_
#define IMU_CALIB_DO_CALIB_HPP_

#include <queue>
#include <string>

#include "imu_calib/accel_calib.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"

namespace imu_calib
{

class DoCalib : public rclcpp::Node
{
public:
  DoCalib();
  bool running() const;

private:
  enum DoCalibState { START, SWITCHING, RECEIVING, COMPUTING, DONE };

  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr imu);

  AccelCalib calib_;
  DoCalibState state_;

  int measurements_per_orientation_;
  int measurements_received_;

  double reference_acceleration_;
  std::string output_file_;

  std::queue<AccelCalib::Orientation> orientations_;
  AccelCalib::Orientation current_orientation_;
  std::string orientation_labels_[6];

  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
};

}  // namespace imu_calib

#endif  // IMU_CALIB_DO_CALIB_HPP_
