#include "chassis_bringup/chassis_drive.hpp"

#include <chrono>
#include <cmath>
#include <cstring>
#include <functional>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace chassis_bringup
{

namespace
{
const double kOdomPoseCovarianceMoving[36] = {
  1e-3, 0,    0,   0,   0,   0,
  0,    1e-3, 0,   0,   0,   0,
  0,    0,    1e6, 0,   0,   0,
  0,    0,    0,   1e6, 0,   0,
  0,    0,    0,   0,   1e6, 0,
  0,    0,    0,   0,   0,   1e3
};

const double kOdomPoseCovarianceStationary[36] = {
  1e-9, 0,    0,    0,   0,   0,
  0,    1e-9, 0,    0,   0,   0,
  0,    0,    1e6,  0,   0,   0,
  0,    0,    0,    1e6, 0,   0,
  0,    0,    0,    0,   1e6, 0,
  0,    0,    0,    0,   0,   1e-9
};

const double kOdomTwistCovarianceMoving[36] = {
  1e-3, 0,    0,   0,   0,   0,
  0,    1e-3, 0,   0,   0,   0,
  0,    0,    1e6, 0,   0,   0,
  0,    0,    0,   1e6, 0,   0,
  0,    0,    0,   0,   1e6, 0,
  0,    0,    0,   0,   0,   1e3
};

const double kOdomTwistCovarianceStationary[36] = {
  1e-9, 0,    0,    0,   0,   0,
  0,    1e-9, 0,    0,   0,   0,
  0,    0,    1e6,  0,   0,   0,
  0,    0,    0,    1e6, 0,   0,
  0,    0,    0,    0,   1e6, 0,
  0,    0,    0,    0,   0,   1e-9
};
}  // namespace

ChassisDrive::ChassisDrive()
: Node("chassis_drive"),
  mahony_filter_(20.0f, 1.0f, 0.0f)
{
  std::memset(rx_buf_, 0, sizeof(rx_buf_));
  std::memset(tx_buf_, 0, sizeof(tx_buf_));

  usart_port_name_ = this->declare_parameter<std::string>("usart_port_name", "/dev/ttyACM0");
  serial_baud_rate_ = this->declare_parameter<int>("serial_baud_rate", 115200);
  odom_frame_id_ = this->declare_parameter<std::string>("odom_frame_id", "odom");
  robot_frame_id_ = this->declare_parameter<std::string>("robot_frame_id", "base_footprint");
  gyro_frame_id_ = this->declare_parameter<std::string>("gyro_frame_id", "imu_link");
  odom_x_scale_ = this->declare_parameter<double>("odom_x_scale", 2.06);
  odom_y_scale_ = this->declare_parameter<double>("odom_y_scale", 1.0);
  odom_z_scale_positive_ = this->declare_parameter<double>("odom_z_scale_positive", 2.1);
  odom_z_scale_negative_ = this->declare_parameter<double>("odom_z_scale_negative", 2.1);
  publish_odom_tf_.store(this->declare_parameter<bool>("publish_odom_tf", false));

  param_cb_handle_ = this->add_on_set_parameters_callback(
    std::bind(&ChassisDrive::onParameterChange, this, std::placeholders::_1));

  voltage_pub_ = this->create_publisher<std_msgs::msg::Float32>("PowerVoltage", 10);
  odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 50);
  imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu/imu_raw", 20);
  odom_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 100,
    std::bind(&ChassisDrive::cmdVelCallback, this, std::placeholders::_1));

  RCLCPP_INFO(
    this->get_logger(),
    "Opening serial port %s at %d baud (publish_odom_tf=%s)...",
    usart_port_name_.c_str(), serial_baud_rate_,
    publish_odom_tf_.load() ? "true" : "false");

  if (serial_.open(usart_port_name_, serial_baud_rate_, 50)) {
    RCLCPP_INFO(this->get_logger(), "Serial port opened successfully.");
  } else {
    RCLCPP_ERROR(
      this->get_logger(),
      "Failed to open serial port: %s. Running without active serial link.",
      serial_.lastError().c_str());
  }

  running_.store(true);
  read_thread_ = std::thread(&ChassisDrive::readLoop, this);
}

ChassisDrive::~ChassisDrive()
{
  running_.store(false);
  if (read_thread_.joinable()) {
    read_thread_.join();
  }
  sendStopCommand();
  serial_.close();
  RCLCPP_INFO(this->get_logger(), "Shutting down chassis_drive and closing serial port.");
}

rcl_interfaces::msg::SetParametersResult ChassisDrive::onParameterChange(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";

  std::lock_guard<std::mutex> lock(param_mutex_);
  for (const auto & param : parameters) {
    const auto & name = param.get_name();
    if (name == "odom_x_scale") {
      odom_x_scale_ = param.as_double();
    } else if (name == "odom_y_scale") {
      odom_y_scale_ = param.as_double();
    } else if (name == "odom_z_scale_positive") {
      odom_z_scale_positive_ = param.as_double();
    } else if (name == "odom_z_scale_negative") {
      odom_z_scale_negative_ = param.as_double();
    } else if (name == "publish_odom_tf") {
      publish_odom_tf_.store(param.as_bool());
    }
  }
  return result;
}

int16_t ChassisDrive::bytesToShort(uint8_t data_low, uint8_t data_high)
{
  return static_cast<int16_t>((static_cast<uint16_t>(data_high) << 8) | data_low);
}

float ChassisDrive::odomTrans(uint8_t data_low, uint8_t data_high)
{
  return static_cast<float>(bytesToShort(data_low, data_high)) / 1000.0f;
}

uint8_t ChassisDrive::checkSum(int count_number, int mode) const
{
  uint8_t sum = 0;
  const uint8_t * ptr = (mode == SEND_DATA_CHECK) ? tx_buf_ : rx_buf_;
  for (int k = 0; k < count_number; ++k) {
    sum ^= ptr[k];
  }
  return sum;
}

void ChassisDrive::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr twist_msg)
{
  std::lock_guard<std::mutex> lock(tx_mutex_);
  tx_buf_[0] = FRAME_HEADER;
  tx_buf_[1] = 0;
  tx_buf_[2] = 0;

  const int16_t linear_x_mm = static_cast<int16_t>(twist_msg->linear.x * 1000.0);
  tx_buf_[3] = static_cast<uint8_t>(linear_x_mm & 0xFF);
  tx_buf_[4] = static_cast<uint8_t>((linear_x_mm >> 8) & 0xFF);

  const int16_t linear_y_mm = static_cast<int16_t>(twist_msg->linear.y * 1000.0);
  tx_buf_[5] = static_cast<uint8_t>(linear_y_mm & 0xFF);
  tx_buf_[6] = static_cast<uint8_t>((linear_y_mm >> 8) & 0xFF);

  const int16_t angular_z_mm = static_cast<int16_t>(twist_msg->angular.z * 1000.0);
  tx_buf_[7] = static_cast<uint8_t>(angular_z_mm & 0xFF);
  tx_buf_[8] = static_cast<uint8_t>((angular_z_mm >> 8) & 0xFF);

  tx_buf_[9] = checkSum(9, SEND_DATA_CHECK);
  tx_buf_[10] = FRAME_TAIL;

  if (serial_.isOpen() && serial_.write(tx_buf_, sizeof(tx_buf_)) < 0) {
    RCLCPP_ERROR_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000,
      "Unable to send data through serial port: %s", serial_.lastError().c_str());
  }
}

void ChassisDrive::sendStopCommand()
{
  if (!serial_.isOpen()) {
    return;
  }
  std::lock_guard<std::mutex> lock(tx_mutex_);
  std::memset(tx_buf_, 0, sizeof(tx_buf_));
  tx_buf_[0] = FRAME_HEADER;
  tx_buf_[9] = checkSum(9, SEND_DATA_CHECK);
  tx_buf_[10] = FRAME_TAIL;
  serial_.write(tx_buf_, sizeof(tx_buf_));
}

bool ChassisDrive::getSensorData()
{
  uint8_t current_byte = 0;
  if (!serial_.readByte(current_byte)) {
    return false;
  }

  if (rx_count_ == 0 && current_byte != FRAME_HEADER) {
    return false;
  }

  rx_buf_[rx_count_++] = current_byte;

  if (rx_count_ == RECEIVE_DATA_SIZE) {
    rx_count_ = 0;
    if (rx_buf_[23] == FRAME_TAIL && checkSum(22, READ_DATA_CHECK) == rx_buf_[22]) {
      robot_vel_.x = odomTrans(rx_buf_[2], rx_buf_[3]);
      robot_vel_.y = odomTrans(rx_buf_[4], rx_buf_[5]);
      robot_vel_.z = odomTrans(rx_buf_[6], rx_buf_[7]);

      mpu6050_raw_.accel_x = bytesToShort(rx_buf_[8], rx_buf_[9]);
      mpu6050_raw_.accel_y = bytesToShort(rx_buf_[10], rx_buf_[11]);
      mpu6050_raw_.accel_z = bytesToShort(rx_buf_[12], rx_buf_[13]);
      mpu6050_raw_.gyro_x = bytesToShort(rx_buf_[14], rx_buf_[15]);
      mpu6050_raw_.gyro_y = bytesToShort(rx_buf_[16], rx_buf_[17]);
      mpu6050_raw_.gyro_z = bytesToShort(rx_buf_[18], rx_buf_[19]);

      imu_state_.linear_acceleration.x = mpu6050_raw_.accel_x / ACCEL_RATIO;
      imu_state_.linear_acceleration.y = mpu6050_raw_.accel_y / ACCEL_RATIO;
      imu_state_.linear_acceleration.z = mpu6050_raw_.accel_z / ACCEL_RATIO;
      imu_state_.angular_velocity.x = mpu6050_raw_.gyro_x * GYROSCOPE_RATIO;
      imu_state_.angular_velocity.y = mpu6050_raw_.gyro_y * GYROSCOPE_RATIO;
      imu_state_.angular_velocity.z = mpu6050_raw_.gyro_z * GYROSCOPE_RATIO;

      power_voltage_ = static_cast<float>(bytesToShort(rx_buf_[20], rx_buf_[21])) / 1000.0f;
      return true;
    }
  }
  return false;
}

void ChassisDrive::publishImu(const rclcpp::Time & stamp)
{
  sensor_msgs::msg::Imu imu_msg;
  imu_msg.header.stamp = stamp;
  imu_msg.header.frame_id = gyro_frame_id_;

  imu_msg.orientation = imu_state_.orientation;
  imu_msg.orientation_covariance[0] = 1e6;
  imu_msg.orientation_covariance[4] = 1e6;
  imu_msg.orientation_covariance[8] = 1e-6;

  imu_msg.angular_velocity = imu_state_.angular_velocity;
  imu_msg.angular_velocity_covariance[0] = 1e6;
  imu_msg.angular_velocity_covariance[4] = 1e6;
  imu_msg.angular_velocity_covariance[8] = 1e-6;

  imu_msg.linear_acceleration = imu_state_.linear_acceleration;
  imu_pub_->publish(imu_msg);
}

void ChassisDrive::publishOdom(const rclcpp::Time & stamp)
{
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, robot_pos_.z);
  const auto odom_quat = tf2::toMsg(q);

  nav_msgs::msg::Odometry odom;
  odom.header.stamp = stamp;
  odom.header.frame_id = odom_frame_id_;
  odom.child_frame_id = robot_frame_id_;

  odom.pose.pose.position.x = robot_pos_.x;
  odom.pose.pose.position.y = robot_pos_.y;
  odom.pose.pose.position.z = 0.0;
  odom.pose.pose.orientation = odom_quat;

  odom.twist.twist.linear.x = robot_vel_.x;
  odom.twist.twist.linear.y = robot_vel_.y;
  odom.twist.twist.angular.z = robot_vel_.z;

  const bool stationary = (robot_vel_.x == 0.0 && robot_vel_.y == 0.0 && robot_vel_.z == 0.0);
  if (stationary) {
    std::memcpy(odom.pose.covariance.data(), kOdomPoseCovarianceStationary, sizeof(kOdomPoseCovarianceStationary));
    std::memcpy(odom.twist.covariance.data(), kOdomTwistCovarianceStationary, sizeof(kOdomTwistCovarianceStationary));
  } else {
    std::memcpy(odom.pose.covariance.data(), kOdomPoseCovarianceMoving, sizeof(kOdomPoseCovarianceMoving));
    std::memcpy(odom.twist.covariance.data(), kOdomTwistCovarianceMoving, sizeof(kOdomTwistCovarianceMoving));
  }
  odom_pub_->publish(odom);

  if (publish_odom_tf_.load()) {
    geometry_msgs::msg::TransformStamped odom_tf;
    odom_tf.header.stamp = stamp;
    odom_tf.header.frame_id = odom_frame_id_;
    odom_tf.child_frame_id = robot_frame_id_;
    odom_tf.transform.translation.x = robot_pos_.x;
    odom_tf.transform.translation.y = robot_pos_.y;
    odom_tf.transform.translation.z = 0.0;
    odom_tf.transform.rotation = odom_quat;
    odom_broadcaster_->sendTransform(odom_tf);
  }
}

void ChassisDrive::publishVoltage()
{
  if (++voltage_pub_counter_ > 10) {
    voltage_pub_counter_ = 0;
    std_msgs::msg::Float32 msg;
    msg.data = power_voltage_;
    voltage_pub_->publish(msg);
  }
}

void ChassisDrive::readLoop()
{
  while (running_.load() && rclcpp::ok()) {
    if (!serial_.isOpen()) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      continue;
    }

    if (!getSensorData()) {
      continue;
    }

    const rclcpp::Time now = this->now();
    if (first_sample_) {
      last_time_ = now;
      first_sample_ = false;
      continue;
    }

    const double dt = (now - last_time_).seconds();
    last_time_ = now;
    if (dt <= 0.0 || dt > 1.0) {
      continue;
    }

    double x_scale, y_scale, z_pos_scale, z_neg_scale;
    {
      std::lock_guard<std::mutex> lock(param_mutex_);
      x_scale = odom_x_scale_;
      y_scale = odom_y_scale_;
      z_pos_scale = odom_z_scale_positive_;
      z_neg_scale = odom_z_scale_negative_;
    }

    robot_vel_.x *= x_scale;
    robot_vel_.y *= y_scale;
    robot_vel_.z *= (robot_vel_.z >= 0.0) ? z_pos_scale : z_neg_scale;

    const double dx = (robot_vel_.x * std::cos(robot_pos_.z) - robot_vel_.y * std::sin(robot_pos_.z)) * dt;
    const double dy = (robot_vel_.x * std::sin(robot_pos_.z) + robot_vel_.y * std::cos(robot_pos_.z)) * dt;
    const double dz = robot_vel_.z * dt;
    robot_pos_.x += dx;
    robot_pos_.y += dy;
    robot_pos_.z += dz;

    mahony_filter_.update(
      static_cast<float>(imu_state_.angular_velocity.x),
      static_cast<float>(imu_state_.angular_velocity.y),
      static_cast<float>(imu_state_.angular_velocity.z),
      static_cast<float>(imu_state_.linear_acceleration.x),
      static_cast<float>(imu_state_.linear_acceleration.y),
      static_cast<float>(imu_state_.linear_acceleration.z),
      imu_state_.orientation);

    publishOdom(now);
    publishImu(now);
    publishVoltage();
  }
}

}  // namespace chassis_bringup

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<chassis_bringup::ChassisDrive>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
