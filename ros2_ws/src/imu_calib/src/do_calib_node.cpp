#include <chrono>
#include <memory>
#include <thread>

#include "imu_calib/do_calib.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<imu_calib::DoCalib>();

  while (rclcpp::ok() && node->running()) {
    rclcpp::spin_some(node);
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  rclcpp::shutdown();
  return 0;
}
