#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "laser_geometry/laser_geometry.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

class ScanToPointcloud : public rclcpp::Node
{
public:
  ScanToPointcloud() : Node("scan_to_pointcloud")
  {
    this->declare_parameter<std::string>("target_frame", "base_link");
    target_frame_ = this->get_parameter("target_frame").as_string();

    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // QoS BEST_EFFORT pour correspondre à Gazebo
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10))
      .reliability(rclcpp::ReliabilityPolicy::BestEffort)
      .durability(rclcpp::DurabilityPolicy::Volatile);

    sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      "/scan", qos,
      std::bind(&ScanToPointcloud::callback, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "/scan_cloud", qos);

    RCLCPP_INFO(this->get_logger(), "scan_to_pointcloud démarré → /scan_cloud");
  }

private:
  void callback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    sensor_msgs::msg::PointCloud2 cloud;
    try {
      projector_.projectLaser(*msg, cloud);
    } catch (const std::exception & e) {
      RCLCPP_WARN(this->get_logger(), "projectLaser: %s", e.what());
      return;
    }

    if (target_frame_ == msg->header.frame_id) {
      pub_->publish(cloud);
      return;
    }

    try {
      auto tf = tf_buffer_->lookupTransform(
        target_frame_, msg->header.frame_id,
        msg->header.stamp, rclcpp::Duration::from_seconds(0.1));
      sensor_msgs::msg::PointCloud2 cloud_tf;
      tf2::doTransform(cloud, cloud_tf, tf);
      cloud_tf.header.frame_id = target_frame_;
      pub_->publish(cloud_tf);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "TF: %s", ex.what());
    }
  }

  laser_geometry::LaserProjection       projector_;
  std::shared_ptr<tf2_ros::Buffer>      tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr  pub_;
  std::string target_frame_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanToPointcloud>());
  rclcpp::shutdown();
  return 0;
}
