#include <chrono>
#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "service_demo_pkg/srv/detect_char.hpp"

using namespace std::chrono_literals;

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = rclcpp::Node::make_shared("client_cpp_node");
  auto client = node->create_client<service_demo_pkg::srv::DetectChar>("detect");

  while (!client->wait_for_service(1s)) {
    if (!rclcpp::ok()) {
      RCLCPP_ERROR(node->get_logger(), "Interrupted while waiting for the service.");
      return 1;
    }
    RCLCPP_INFO(node->get_logger(), "Service 'detect' not available, waiting...");
  }

  auto request = std::make_shared<service_demo_pkg::srv::DetectChar::Request>();
  request->detect_flag = 1;

  auto future = client->async_send_request(request);
  if (rclcpp::spin_until_future_complete(node, future) == rclcpp::FutureReturnCode::SUCCESS) {
    RCLCPP_INFO(node->get_logger(), "Response: %s", future.get()->char_type.c_str());
  } else {
    RCLCPP_ERROR(node->get_logger(), "Failed to call service 'detect'");
  }

  rclcpp::shutdown();
  return 0;
}
