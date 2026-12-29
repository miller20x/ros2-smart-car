#include <memory>

#include "imu_calib/apply_calib.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<imu_calib::ApplyCalib>();
  if (node->ready()) {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return node->ready() ? 0 : 1;
}
