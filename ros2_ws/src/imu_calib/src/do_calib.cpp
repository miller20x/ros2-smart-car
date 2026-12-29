#include "imu_calib/do_calib.hpp"

#include <functional>
#include <iostream>

namespace imu_calib
{

DoCalib::DoCalib()
: Node("do_calib"),
  state_(START),
  measurements_received_(0),
  current_orientation_(AccelCalib::XPOS)
{
  measurements_per_orientation_ = this->declare_parameter<int>("measurements", 500);
  reference_acceleration_ = this->declare_parameter<double>("reference_acceleration", 9.80665);
  output_file_ = this->declare_parameter<std::string>("output_file", "imu_calib.yaml");

  imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
    "imu", 10,
    std::bind(&DoCalib::imuCallback, this, std::placeholders::_1));

  orientations_.push(AccelCalib::XPOS);
  orientations_.push(AccelCalib::XNEG);
  orientations_.push(AccelCalib::YPOS);
  orientations_.push(AccelCalib::YNEG);
  orientations_.push(AccelCalib::ZPOS);
  orientations_.push(AccelCalib::ZNEG);

  orientation_labels_[AccelCalib::XPOS] = "X+";
  orientation_labels_[AccelCalib::XNEG] = "X-";
  orientation_labels_[AccelCalib::YPOS] = "Y+";
  orientation_labels_[AccelCalib::YNEG] = "Y-";
  orientation_labels_[AccelCalib::ZPOS] = "Z+";
  orientation_labels_[AccelCalib::ZNEG] = "Z-";

  RCLCPP_INFO(this->get_logger(), "Waiting for IMU data on topic 'imu'...");
}

bool DoCalib::running() const
{
  return state_ != DONE;
}

void DoCalib::imuCallback(const sensor_msgs::msg::Imu::SharedPtr imu)
{
  bool accepted = false;

  switch (state_) {
    case START:
      calib_.beginCalib(6 * measurements_per_orientation_, reference_acceleration_);
      state_ = SWITCHING;
      break;

    case SWITCHING:
      if (orientations_.empty()) {
        state_ = COMPUTING;
      } else {
        current_orientation_ = orientations_.front();
        orientations_.pop();
        measurements_received_ = 0;

        std::cout << "Orient IMU with " << orientation_labels_[current_orientation_]
                  << " axis up and press Enter" << std::flush;
        std::cin.get();
        std::cout << "Recording measurements..." << std::flush;

        state_ = RECEIVING;
      }
      break;

    case RECEIVING:
      accepted = calib_.addMeasurement(
        current_orientation_,
        imu->linear_acceleration.x,
        imu->linear_acceleration.y,
        imu->linear_acceleration.z);

      measurements_received_ += accepted ? 1 : 0;
      if (measurements_received_ >= measurements_per_orientation_) {
        std::cout << " Done." << std::endl;
        state_ = SWITCHING;
      }
      break;

    case COMPUTING:
      std::cout << "Computing calibration parameters..." << std::flush;
      if (calib_.computeCalib()) {
        std::cout << " Success!" << std::endl;
        std::cout << "Saving calibration file to " << output_file_ << "..." << std::flush;
        if (calib_.saveCalib(output_file_)) {
          std::cout << " Success!" << std::endl;
        } else {
          std::cout << " Failed." << std::endl;
          RCLCPP_ERROR(this->get_logger(), "Failed to save calibration file: %s", output_file_.c_str());
        }
      } else {
        std::cout << " Failed." << std::endl;
        RCLCPP_ERROR(this->get_logger(), "Calibration computation failed");
      }
      state_ = DONE;
      break;

    case DONE:
      break;
  }
}

}  // namespace imu_calib
