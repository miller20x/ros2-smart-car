#include <cmath>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "topic_demo_pkg/msg/gps.hpp"

class GpsListenerNode : public rclcpp::Node
{
public:
  GpsListenerNode()
  : Node("gps_listener_cpp_node")
  {
    sub_ = this->create_subscription<topic_demo_pkg::msg::Gps>(
      "gps_talker", 10,
      [this](const topic_demo_pkg::msg::Gps::SharedPtr msg) {
        const float distance = std::sqrt(msg->x * msg->x + msg->y * msg->y);
        RCLCPP_INFO(
          this->get_logger(),
          "Listener: Distance to origin = %f, state: %s",
          distance, msg->state.c_str());
      });
  }

private:
  rclcpp::Subscription<topic_demo_pkg::msg::Gps>::SharedPtr sub_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GpsListenerNode>());
  rclcpp::shutdown();
  return 0;
}
