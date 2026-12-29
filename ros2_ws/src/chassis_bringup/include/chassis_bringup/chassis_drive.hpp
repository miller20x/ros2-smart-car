#ifndef CHASSIS_BRINGUP_CHASSIS_DRIVE_HPP_
#define CHASSIS_BRINGUP_CHASSIS_DRIVE_HPP_

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "chassis_bringup/Quaternion_Solution.hpp"
#include "chassis_bringup/posix_serial.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rcl_interfaces/msg/set_parameters_result.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "std_msgs/msg/float32.hpp"
#include "tf2_ros/transform_broadcaster.h"

#define FRAME_HEADER      0x7B
#define FRAME_TAIL        0x7D
#define RECEIVE_DATA_SIZE 24
#define SEND_DATA_SIZE    11

#define SEND_DATA_CHECK   1
#define READ_DATA_CHECK   0

// Gyroscope raw data to rad/s conversion factor (range +/- 500 deg/s)
#define GYROSCOPE_RATIO   0.00026644f
// Accelerometer raw data to m/s^2 conversion factor (range +/- 2g)
#define ACCEL_RATIO       1671.84f

namespace chassis_bringup
{

struct VelPosData
{
  double x{0.0};
  double y{0.0};
  double z{0.0};
};

struct Mpu6050RawData
{
  int16_t accel_x{0};
  int16_t accel_y{0};
  int16_t accel_z{0};
  int16_t gyro_x{0};
  int16_t gyro_y{0};
  int16_t gyro_z{0};
};

class ChassisDrive : public rclcpp::Node
{
public:
  ChassisDrive();
  ~ChassisDrive() override;

private:
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr twist_msg);
  rcl_interfaces::msg::SetParametersResult onParameterChange(
    const std::vector<rclcpp::Parameter> & parameters);

  void readLoop();
  bool getSensorData();
  void publishOdom(const rclcpp::Time & stamp);
  void publishImu(const rclcpp::Time & stamp);
  void publishVoltage();
  void sendStopCommand();

  static int16_t bytesToShort(uint8_t data_low, uint8_t data_high);
  static float odomTrans(uint8_t data_low, uint8_t data_high);
  uint8_t checkSum(int count_number, int mode) const;

  // ROS 2 interfaces
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr voltage_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> odom_broadcaster_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  // Serial communication & background reader thread
  PosixSerial serial_;
  std::thread read_thread_;
  std::atomic<bool> running_{false};

  // Parameters
  std::string usart_port_name_;
  int serial_baud_rate_{115200};
  std::string odom_frame_id_;
  std::string robot_frame_id_;
  std::string gyro_frame_id_;
  std::mutex param_mutex_;
  double odom_x_scale_{2.06};
  double odom_y_scale_{1.0};
  double odom_z_scale_positive_{2.1};
  double odom_z_scale_negative_{2.1};
  std::atomic<bool> publish_odom_tf_{false};

  // State & protocol buffers
  rclcpp::Time last_time_;
  bool first_sample_{true};
  std::mutex tx_mutex_;
  uint8_t rx_buf_[RECEIVE_DATA_SIZE]{};
  uint8_t tx_buf_[SEND_DATA_SIZE]{};
  int rx_count_{0};

  VelPosData robot_pos_;
  VelPosData robot_vel_;
  Mpu6050RawData mpu6050_raw_;
  sensor_msgs::msg::Imu imu_state_;
  MahonyFilter mahony_filter_;
  float power_voltage_{0.0f};
  int voltage_pub_counter_{0};
};

}  // namespace chassis_bringup

#endif  // CHASSIS_BRINGUP_CHASSIS_DRIVE_HPP_
