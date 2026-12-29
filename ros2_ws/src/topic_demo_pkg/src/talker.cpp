#include <chrono>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/string.hpp"

using namespace std::chrono_literals;

class TalkerNode : public rclcpp::Node
{
public:
  TalkerNode()
  : Node("talk_cpp_node"), count_(0)
  {
    pub_ = this->create_publisher<std_msgs::msg::String>("talker", 10);
    timer_ = this->create_wall_timer(100ms, [this]() {
      std_msgs::msg::String msg;
      msg.data = "hello " + std::to_string(count_++);
      pub_->publish(msg);
      RCLCPP_INFO(this->get_logger(), "Publishing: '%s'", msg.data.c_str());
    });
  }

private:
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  int count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TalkerNode>());
  rclcpp::shutdown();
  return 0;
}
