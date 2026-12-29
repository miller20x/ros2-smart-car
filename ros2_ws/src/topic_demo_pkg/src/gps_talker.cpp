#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "topic_demo_pkg/msg/gps.hpp"

using namespace std::chrono_literals;

class GpsTalkerNode : public rclcpp::Node
{
public:
  GpsTalkerNode()
  : Node("gps_talk_cpp_node")
  {
    msg_.state = "ok";
    msg_.x = 3.0f;
    msg_.y = 4.0f;
    pub_ = this->create_publisher<topic_demo_pkg::msg::Gps>("gps_talker", 10);
    timer_ = this->create_wall_timer(100ms, [this]() {
      msg_.x *= 1.01f;
      msg_.y *= 1.02f;
      pub_->publish(msg_);
    });
  }

private:
  rclcpp::Publisher<topic_demo_pkg::msg::Gps>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  topic_demo_pkg::msg::Gps msg_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GpsTalkerNode>());
  rclcpp::shutdown();
  return 0;
}
