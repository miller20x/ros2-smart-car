#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "service_demo_pkg/srv/detect_char.hpp"

class DetectServerNode : public rclcpp::Node
{
public:
  DetectServerNode()
  : Node("server_cpp_node")
  {
    service_ = this->create_service<service_demo_pkg::srv::DetectChar>(
      "detect",
      [this](
        const std::shared_ptr<service_demo_pkg::srv::DetectChar::Request> req,
        std::shared_ptr<service_demo_pkg::srv::DetectChar::Response> resp)
      {
        const int flag = req->detect_flag;
        RCLCPP_INFO(this->get_logger(), "I got request: %d", flag);
        if (flag != 0) {
          resp->char_type = "I am server, detected miller_ros_car";
        } else {
          resp->char_type = "I am server, waiting for detect";
        }
      });
  }

private:
  rclcpp::Service<service_demo_pkg::srv::DetectChar>::SharedPtr service_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DetectServerNode>());
  rclcpp::shutdown();
  return 0;
}
