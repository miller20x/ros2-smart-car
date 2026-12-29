#include "velodyne_gazebo_plugins/GazeboRosVelodyneLaser.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>

#include <gazebo/common/Exception.hh>
#include <gazebo/sensors/Sensor.hh>
#include <gazebo/transport/Node.hh>
#if GAZEBO_GPU_RAY
#include <gazebo/sensors/GpuRaySensor.hh>
#define RaySensor GpuRaySensor
#define STR_GPU_ "GPU "
#else
#include <gazebo/sensors/RaySensor.hh>
#define STR_GPU_ ""
#endif

namespace gazebo
{

GZ_REGISTER_SENSOR_PLUGIN(GazeboRosVelodyneLaser)

GazeboRosVelodyneLaser::GazeboRosVelodyneLaser()
: min_intensity_(std::numeric_limits<double>::lowest()),
  min_range_(0.0),
  max_range_(std::numeric_limits<double>::infinity()),
  gaussian_noise_(0.0)
{
}

GazeboRosVelodyneLaser::~GazeboRosVelodyneLaser()
{
  std::lock_guard<std::mutex> lock(lock_);
  if (sub_check_timer_) {
    sub_check_timer_->cancel();
    sub_check_timer_.reset();
  }
  if (sub_) {
    sub_->Unsubscribe();
    sub_.reset();
  }
}

void GazeboRosVelodyneLaser::Load(sensors::SensorPtr _parent, sdf::ElementPtr _sdf)
{
  RayPlugin::Load(_parent, _sdf);

  gazebo_node_ = gazebo::transport::NodePtr(new gazebo::transport::Node());
  gazebo_node_->Init();

  parent_ray_sensor_ = std::dynamic_pointer_cast<sensors::RaySensor>(_parent);
  if (!parent_ray_sensor_) {
    gzthrow("GazeboRosVelodyne" << STR_GPU_ << "Laser requires a " << STR_GPU_ << "Ray Sensor parent");
  }

  ros_node_ = gazebo_ros::Node::Get(_sdf);

  if (_sdf->HasElement("frame_name")) {
    frame_name_ = _sdf->Get<std::string>("frame_name");
  } else if (_sdf->HasElement("frameName")) {
    frame_name_ = _sdf->Get<std::string>("frameName");
  } else {
    frame_name_ = "velodyne";
  }

  if (_sdf->HasElement("topicName")) {
    topic_name_ = _sdf->Get<std::string>("topicName");
  } else {
    topic_name_ = "~/out";
  }

  min_range_ = _sdf->Get<double>("min_range", 0.0).first;
  max_range_ = _sdf->Get<double>("max_range", std::numeric_limits<double>::infinity()).first;
  min_intensity_ = _sdf->Get<double>("min_intensity", std::numeric_limits<double>::lowest()).first;

  if (_sdf->HasElement("gaussian_noise")) {
    gaussian_noise_ = _sdf->Get<double>("gaussian_noise");
  } else if (_sdf->HasElement("gaussianNoise")) {
    gaussian_noise_ = _sdf->Get<double>("gaussianNoise");
  } else {
    gaussian_noise_ = 0.0;
  }

  pub_ = ros_node_->create_publisher<sensor_msgs::msg::PointCloud2>(
    topic_name_, rclcpp::SensorDataQoS());

  parent_ray_sensor_->SetActive(false);

  sub_check_timer_ = ros_node_->create_wall_timer(
    std::chrono::milliseconds(100),
    std::bind(&GazeboRosVelodyneLaser::checkSubscribers, this));

  RCLCPP_INFO(
    ros_node_->get_logger(),
    "Velodyne %slaser plugin ready (%d lasers, frame=%s, topic=%s)",
    STR_GPU_, parent_ray_sensor_->VerticalRangeCount(),
    frame_name_.c_str(), pub_->get_topic_name());
}

void GazeboRosVelodyneLaser::checkSubscribers()
{
  std::lock_guard<std::mutex> lock(lock_);
  if (!pub_ || !parent_ray_sensor_) {
    return;
  }

  if (pub_->get_subscription_count() > 0) {
    if (!sub_) {
      sub_ = gazebo_node_->Subscribe(
        parent_ray_sensor_->Topic(),
        &GazeboRosVelodyneLaser::OnScan, this);
    }
    parent_ray_sensor_->SetActive(true);
  } else {
    if (sub_) {
      sub_->Unsubscribe();
      sub_.reset();
    }
    parent_ray_sensor_->SetActive(false);
  }
}

void GazeboRosVelodyneLaser::OnScan(ConstLaserScanStampedPtr & _msg)
{
  const ignition::math::Angle max_angle = parent_ray_sensor_->AngleMax();
  const ignition::math::Angle min_angle = parent_ray_sensor_->AngleMin();
  const double max_range = parent_ray_sensor_->RangeMax();
  const double min_range = parent_ray_sensor_->RangeMin();
  const int range_count = parent_ray_sensor_->RangeCount();
  const int vertical_ray_count = parent_ray_sensor_->VerticalRayCount();
  const int vertical_range_count = parent_ray_sensor_->VerticalRangeCount();
  const ignition::math::Angle vertical_max_angle = parent_ray_sensor_->VerticalAngleMax();
  const ignition::math::Angle vertical_min_angle = parent_ray_sensor_->VerticalAngleMin();

  const double y_diff = max_angle.Radian() - min_angle.Radian();
  const double p_diff = vertical_max_angle.Radian() - vertical_min_angle.Radian();
  const double eff_min = std::max(min_range_, min_range);
  const double eff_max = std::min(max_range_, max_range);

  constexpr uint32_t POINT_STEP = 22;
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.frame_id = frame_name_;
  msg.header.stamp.sec = _msg->time().sec();
  msg.header.stamp.nanosec = _msg->time().nsec();

  msg.fields.resize(6);
  msg.fields[0].name = "x";
  msg.fields[0].offset = 0;
  msg.fields[0].datatype = sensor_msgs::msg::PointField::FLOAT32;
  msg.fields[0].count = 1;
  msg.fields[1].name = "y";
  msg.fields[1].offset = 4;
  msg.fields[1].datatype = sensor_msgs::msg::PointField::FLOAT32;
  msg.fields[1].count = 1;
  msg.fields[2].name = "z";
  msg.fields[2].offset = 8;
  msg.fields[2].datatype = sensor_msgs::msg::PointField::FLOAT32;
  msg.fields[2].count = 1;
  msg.fields[3].name = "intensity";
  msg.fields[3].offset = 12;
  msg.fields[3].datatype = sensor_msgs::msg::PointField::FLOAT32;
  msg.fields[3].count = 1;
  msg.fields[4].name = "ring";
  msg.fields[4].offset = 16;
  msg.fields[4].datatype = sensor_msgs::msg::PointField::UINT16;
  msg.fields[4].count = 1;
  msg.fields[5].name = "time";
  msg.fields[5].offset = 18;
  msg.fields[5].datatype = sensor_msgs::msg::PointField::FLOAT32;
  msg.fields[5].count = 1;

  msg.data.resize(static_cast<size_t>(vertical_range_count) * static_cast<size_t>(range_count) * POINT_STEP);

  uint8_t * ptr = msg.data.data();
  for (int i = 0; i < range_count; ++i) {
    for (int j = 0; j < vertical_range_count; ++j) {
      double r = _msg->scan().ranges(i + j * range_count);
      const double intensity = _msg->scan().intensities(i + j * range_count);
      if (r <= eff_min || r >= eff_max || intensity < min_intensity_) {
        continue;
      }

      if (gaussian_noise_ != 0.0) {
        r += gaussianKernel(0.0, gaussian_noise_);
      }

      const double y_angle = (range_count > 1)
        ? (i * y_diff / (range_count - 1) + min_angle.Radian())
        : min_angle.Radian();
      const double p_angle = (vertical_ray_count > 1)
        ? (j * p_diff / (vertical_range_count - 1) + vertical_min_angle.Radian())
        : vertical_min_angle.Radian();

      if (r > eff_min && r < eff_max) {
        *reinterpret_cast<float *>(ptr + 0) = static_cast<float>(r * std::cos(p_angle) * std::cos(y_angle));
        *reinterpret_cast<float *>(ptr + 4) = static_cast<float>(r * std::cos(p_angle) * std::sin(y_angle));
        *reinterpret_cast<float *>(ptr + 8) = static_cast<float>(r * std::sin(p_angle));
        *reinterpret_cast<float *>(ptr + 12) = static_cast<float>(intensity);
        *reinterpret_cast<uint16_t *>(ptr + 16) = static_cast<uint16_t>(j);
        *reinterpret_cast<float *>(ptr + 18) = 0.0f;
        ptr += POINT_STEP;
      }
    }
  }

  msg.point_step = POINT_STEP;
  msg.row_step = static_cast<uint32_t>(ptr - msg.data.data());
  msg.height = 1;
  msg.width = msg.row_step / POINT_STEP;
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.data.resize(msg.row_step);

  pub_->publish(msg);
}

}  // namespace gazebo
