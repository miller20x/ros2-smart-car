//
// The MIT License (MIT)
//
// Copyright (c) 2020 EAIBOT. All rights reserved.
// Ported to ROS 2 Humble (rclcpp).
//

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>

#include "geometry_msgs/msg/point32.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud.hpp"
#include "src/CYdLidar.h"
#include "std_srvs/srv/empty.hpp"
#include "ydlidar_config.h"

#define SDKROSVersion "1.0.2-ros2"

class YdlidarRosDriver : public rclcpp::Node
{
public:
  YdlidarRosDriver()
  : Node("ydlidar_ros_driver"),
    initialized_(false)
  {
    RCLCPP_INFO(this->get_logger(), "YDLIDAR ROS 2 Driver Version: %s", SDKROSVersion);

    // Declare string parameters
    std::string port = this->declare_parameter<std::string>("port", "/dev/ydlidar");
    std::string ignore_array = this->declare_parameter<std::string>("ignore_array", "");
    frame_id_ = this->declare_parameter<std::string>("frame_id", "laser_frame");

    // Declare integer parameters
    int baudrate = this->declare_parameter<int>("baudrate", 115200);
    int lidar_type = this->declare_parameter<int>("lidar_type", TYPE_TRIANGLE);
    int device_type = this->declare_parameter<int>("device_type", YDLIDAR_TYPE_SERIAL);
    int sample_rate = this->declare_parameter<int>("sample_rate", 3);
    int abnormal_check_count = this->declare_parameter<int>("abnormal_check_count", 4);
    int intensity_bit = this->declare_parameter<int>("intensity_bit", 10);

    // Declare boolean parameters
    bool resolution_fixed = this->declare_parameter<bool>("resolution_fixed", true);
    bool reversion = this->declare_parameter<bool>("reversion", false);
    bool inverted = this->declare_parameter<bool>("inverted", true);
    bool auto_reconnect = this->declare_parameter<bool>("auto_reconnect", true);
    bool is_single_channel = this->declare_parameter<bool>("isSingleChannel", true);
    bool intensity = this->declare_parameter<bool>("intensity", false);
    bool support_motor_dtr = this->declare_parameter<bool>("support_motor_dtr", true);
    invalid_range_is_inf_ = this->declare_parameter<bool>("invalid_range_is_inf", false);
    point_cloud_preservative_ = this->declare_parameter<bool>("point_cloud_preservative", false);

    // Declare floating-point parameters as double (YAML float default in ROS 2), cast to float for SDK
    float angle_max = static_cast<float>(this->declare_parameter<double>("angle_max", 180.0));
    float angle_min = static_cast<float>(this->declare_parameter<double>("angle_min", -180.0));
    float range_max = static_cast<float>(this->declare_parameter<double>("range_max", 12.0));
    float range_min = static_cast<float>(this->declare_parameter<double>("range_min", 0.1));
    float frequency = static_cast<float>(this->declare_parameter<double>("frequency", 10.0));

    // Configure YDLIDAR SDK
    laser_.setlidaropt(LidarPropSerialPort, port.c_str(), port.size());
    laser_.setlidaropt(LidarPropIgnoreArray, ignore_array.c_str(), ignore_array.size());
    laser_.setlidaropt(LidarPropSerialBaudrate, &baudrate, sizeof(int));
    laser_.setlidaropt(LidarPropLidarType, &lidar_type, sizeof(int));
    laser_.setlidaropt(LidarPropDeviceType, &device_type, sizeof(int));
    laser_.setlidaropt(LidarPropSampleRate, &sample_rate, sizeof(int));
    laser_.setlidaropt(LidarPropAbnormalCheckCount, &abnormal_check_count, sizeof(int));
    laser_.setlidaropt(LidarPropIntenstiyBit, &intensity_bit, sizeof(int));
    laser_.setlidaropt(LidarPropFixedResolution, &resolution_fixed, sizeof(bool));
    laser_.setlidaropt(LidarPropReversion, &reversion, sizeof(bool));
    laser_.setlidaropt(LidarPropInverted, &inverted, sizeof(bool));
    laser_.setlidaropt(LidarPropAutoReconnect, &auto_reconnect, sizeof(bool));
    laser_.setlidaropt(LidarPropSingleChannel, &is_single_channel, sizeof(bool));
    laser_.setlidaropt(LidarPropIntenstiy, &intensity, sizeof(bool));
    laser_.setlidaropt(LidarPropSupportMotorDtrCtrl, &support_motor_dtr, sizeof(bool));
    laser_.setlidaropt(LidarPropMaxAngle, &angle_max, sizeof(float));
    laser_.setlidaropt(LidarPropMinAngle, &angle_min, sizeof(float));
    laser_.setlidaropt(LidarPropMaxRange, &range_max, sizeof(float));
    laser_.setlidaropt(LidarPropMinRange, &range_min, sizeof(float));
    laser_.setlidaropt(LidarPropScanFrequency, &frequency, sizeof(float));

    // Reliable QoS is compatible with both Reliable (RViz2) and BestEffort (Nav2/SLAM) subscribers
    auto scan_qos = rclcpp::QoS(rclcpp::KeepLast(10)).reliable().durability_volatile();
    scan_pub_ = this->create_publisher<sensor_msgs::msg::LaserScan>("scan", scan_qos);
    pc_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud>("point_cloud", scan_qos);

    stop_srv_ = this->create_service<std_srvs::srv::Empty>(
      "stop_scan",
      std::bind(&YdlidarRosDriver::stopScanCallback, this, std::placeholders::_1, std::placeholders::_2));
    start_srv_ = this->create_service<std_srvs::srv::Empty>(
      "start_scan",
      std::bind(&YdlidarRosDriver::startScanCallback, this, std::placeholders::_1, std::placeholders::_2));

    bool ret = laser_.initialize();
    if (ret) {
      ret = laser_.turnOn();
      if (ret) {
        initialized_ = true;
        RCLCPP_INFO(this->get_logger(), "YDLIDAR initialized on port %s (%d baud)", port.c_str(), baudrate);
      } else {
        RCLCPP_ERROR(this->get_logger(), "Failed to start YDLIDAR scanning: %s", laser_.DescribeError());
      }
    } else {
      RCLCPP_ERROR(this->get_logger(), "Failed to initialize YDLIDAR: %s", laser_.DescribeError());
    }

    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(33),
      std::bind(&YdlidarRosDriver::publishScan, this));
  }

  ~YdlidarRosDriver() override
  {
    std::lock_guard<std::mutex> lock(laser_mutex_);
    if (initialized_) {
      laser_.turnOff();
      RCLCPP_INFO(this->get_logger(), "[YDLIDAR INFO] Now YDLIDAR is stopping ...");
      laser_.disconnecting();
    }
  }

  bool isInitialized() const {return initialized_;}

private:
  void stopScanCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
    std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/)
  {
    std::lock_guard<std::mutex> lock(laser_mutex_);
    RCLCPP_DEBUG(this->get_logger(), "Stop scan");
    laser_.turnOff();
  }

  void startScanCallback(
    const std::shared_ptr<std_srvs::srv::Empty::Request> /*req*/,
    std::shared_ptr<std_srvs::srv::Empty::Response> /*res*/)
  {
    std::lock_guard<std::mutex> lock(laser_mutex_);
    RCLCPP_DEBUG(this->get_logger(), "Start scan");
    laser_.turnOn();
  }

  void publishScan()
  {
    std::lock_guard<std::mutex> lock(laser_mutex_);
    if (!initialized_) {
      return;
    }

    LaserScan scan;
    if (!laser_.doProcessSimple(scan)) {
      RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "Failed to get Lidar Data");
      return;
    }

    auto scan_msg = std::make_unique<sensor_msgs::msg::LaserScan>();
    auto pc_msg = std::make_unique<sensor_msgs::msg::PointCloud>();

    if (scan.stamp > 0) {
      scan_msg->header.stamp.sec = static_cast<int32_t>(scan.stamp / 1000000000ULL);
      scan_msg->header.stamp.nanosec = static_cast<uint32_t>(scan.stamp % 1000000000ULL);
    } else {
      scan_msg->header.stamp = this->now();
    }
    scan_msg->header.frame_id = frame_id_;
    pc_msg->header = scan_msg->header;

    scan_msg->angle_min = scan.config.min_angle;
    scan_msg->angle_max = scan.config.max_angle;
    scan_msg->angle_increment = scan.config.angle_increment;
    scan_msg->scan_time = scan.config.scan_time;
    scan_msg->time_increment = scan.config.time_increment;
    scan_msg->range_min = scan.config.min_range;
    scan_msg->range_max = scan.config.max_range;

    if (scan.config.angle_increment <= 0.0f) {
      return;
    }

    int size = static_cast<int>(
      (scan.config.max_angle - scan.config.min_angle) / scan.config.angle_increment) + 1;
    if (size <= 0) {
      return;
    }

    scan_msg->ranges.resize(
      size,
      invalid_range_is_inf_ ? std::numeric_limits<float>::infinity() : 0.0f);
    scan_msg->intensities.resize(size, 0.0f);

    pc_msg->channels.resize(2);
    const int idx_intensity = 0;
    const int idx_timestamp = 1;
    pc_msg->channels[idx_intensity].name = "intensities";
    pc_msg->channels[idx_timestamp].name = "stamps";

    for (size_t i = 0; i < scan.points.size(); ++i) {
      const auto & pt = scan.points[i];
      int index = static_cast<int>(
        std::ceil((pt.angle - scan.config.min_angle) / scan.config.angle_increment));

      if (index >= 0 && index < size) {
        if (pt.range >= scan.config.min_range) {
          scan_msg->ranges[index] = pt.range;
          scan_msg->intensities[index] = pt.intensity;
        }
      }

      if (point_cloud_preservative_ ||
        (pt.range >= scan.config.min_range && pt.range <= scan.config.max_range))
      {
        geometry_msgs::msg::Point32 point;
        point.x = pt.range * std::cos(pt.angle);
        point.y = pt.range * std::sin(pt.angle);
        point.z = 0.0f;
        pc_msg->points.push_back(point);
        pc_msg->channels[idx_intensity].values.push_back(pt.intensity);
        pc_msg->channels[idx_timestamp].values.push_back(
          static_cast<float>(i) * scan.config.time_increment);
      }
    }

    scan_pub_->publish(std::move(scan_msg));
    pc_pub_->publish(std::move(pc_msg));
  }

  CYdLidar laser_;
  std::mutex laser_mutex_;
  bool initialized_;
  std::string frame_id_;
  bool invalid_range_is_inf_{false};
  bool point_cloud_preservative_{false};

  rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr scan_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud>::SharedPtr pc_pub_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr stop_srv_;
  rclcpp::Service<std_srvs::srv::Empty>::SharedPtr start_srv_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<YdlidarRosDriver>();
  if (node->isInitialized()) {
    rclcpp::spin(node);
  }
  rclcpp::shutdown();
  return 0;
}
