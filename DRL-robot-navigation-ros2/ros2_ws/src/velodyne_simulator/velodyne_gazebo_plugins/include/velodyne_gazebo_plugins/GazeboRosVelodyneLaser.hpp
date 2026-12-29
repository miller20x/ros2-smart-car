#ifndef GAZEBO_ROS_VELODYNE_LASER_HPP_
#define GAZEBO_ROS_VELODYNE_LASER_HPP_

#ifndef GAZEBO_GPU_RAY
#define GAZEBO_GPU_RAY 0
#endif

#include <cmath>
#include <cstdlib>
#include <mutex>
#include <string>

#include <gazebo/common/Plugin.hh>
#include <gazebo/msgs/MessageTypes.hh>
#include <gazebo/physics/physics.hh>
#include <gazebo/sensors/SensorTypes.hh>
#include <gazebo/transport/TransportTypes.hh>
#if GAZEBO_GPU_RAY
#include <gazebo/plugins/GpuRayPlugin.hh>
#else
#include <gazebo/plugins/RayPlugin.hh>
#endif
#include <gazebo_ros/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sdf/Param.hh>
#include <sensor_msgs/msg/point_cloud2.hpp>

#if GAZEBO_GPU_RAY
#define GazeboRosVelodyneLaser GazeboRosVelodyneGpuLaser
#define RayPlugin GpuRayPlugin
#define RaySensorPtr GpuRaySensorPtr
#endif

namespace gazebo
{

class GazeboRosVelodyneLaser : public RayPlugin
{
public:
  GazeboRosVelodyneLaser();
  ~GazeboRosVelodyneLaser() override;

  void Load(sensors::SensorPtr _parent, sdf::ElementPtr _sdf) override;

private:
  void checkSubscribers();
  void OnScan(ConstLaserScanStampedPtr & _msg);

  static double gaussianKernel(double mu, double sigma)
  {
    double u = (static_cast<double>(std::rand()) + 1.0) / (static_cast<double>(RAND_MAX) + 1.0);
    double v = static_cast<double>(std::rand()) / static_cast<double>(RAND_MAX);
    return sigma * (std::sqrt(-2.0 * std::log(u)) * std::cos(2.0 * M_PI * v)) + mu;
  }

  sensors::RaySensorPtr parent_ray_sensor_;
  gazebo_ros::Node::SharedPtr ros_node_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr sub_check_timer_;

  std::string topic_name_;
  std::string frame_name_;
  double min_intensity_;
  double min_range_;
  double max_range_;
  double gaussian_noise_;

  std::mutex lock_;
  gazebo::transport::NodePtr gazebo_node_;
  gazebo::transport::SubscriberPtr sub_;
};

}  // namespace gazebo

#endif  // GAZEBO_ROS_VELODYNE_LASER_HPP_
