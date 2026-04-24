/**
 * fusion_node.cpp — LiDAR-Camera Fusion Pipeline
 * ────────────────────────────────────────────────
 * 1. Sync /scan_cloud + /preprocessed/image_raw (ApproximateTime)
 * 2. Transform nuage → camera_optical_link (TF2)
 * 3. Projection pinhole : u = fx*X/Z + cx, v = fy*Y/Z + cy
 * 4. Colore chaque point avec le pixel BGR correspondant
 * 5. Clustering EuclideanCluster (PCL)
 * 6. Publie /fused_cloud, /detection_image, /obstacles
 */

#include <memory>
#include <string>
#include <vector>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_sensor_msgs/tf2_sensor_msgs.hpp"

#include "message_filters/subscriber.h"
#include "message_filters/synchronizer.h"
#include "message_filters/sync_policies/approximate_time.h"

#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/opencv.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/segmentation/extract_clusters.h>
#include <pcl/search/kdtree.h>

using SyncPolicy = message_filters::sync_policies::ApproximateTime<
  sensor_msgs::msg::PointCloud2, sensor_msgs::msg::Image>;

class FusionNode : public rclcpp::Node
{
public:
  FusionNode() : Node("fusion_node")
  {
    this->declare_parameter<std::string>("camera_frame",     "camera_optical_link");
    this->declare_parameter<std::string>("base_frame",       "base_link");
    this->declare_parameter<int>   ("image_width",     640);
    this->declare_parameter<int>   ("image_height",    480);
    this->declare_parameter<double>("fx",              554.25);
    this->declare_parameter<double>("fy",              554.25);
    this->declare_parameter<double>("cx",              320.0);
    this->declare_parameter<double>("cy",              240.0);
    this->declare_parameter<double>("cluster_tolerance", 0.3);
    this->declare_parameter<int>   ("min_cluster_size",  5);
    this->declare_parameter<int>   ("max_cluster_size",  500);

    cam_frame_   = this->get_parameter("camera_frame").as_string();
    base_frame_  = this->get_parameter("base_frame").as_string();
    img_w_       = this->get_parameter("image_width").as_int();
    img_h_       = this->get_parameter("image_height").as_int();
    fx_ = this->get_parameter("fx").as_double();
    fy_ = this->get_parameter("fy").as_double();
    cx_ = this->get_parameter("cx").as_double();
    cy_ = this->get_parameter("cy").as_double();
    cl_tol_  = this->get_parameter("cluster_tolerance").as_double();
    cl_min_  = this->get_parameter("min_cluster_size").as_int();
    cl_max_  = this->get_parameter("max_cluster_size").as_int();

    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // QoS BEST_EFFORT partout — cohérent avec Gazebo et sensor_preprocessing
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10))
      .reliability(rclcpp::ReliabilityPolicy::BestEffort)
      .durability(rclcpp::DurabilityPolicy::Volatile);

    cloud_sub_.subscribe(this, "/scan_cloud",
      qos.get_rmw_qos_profile());
    image_sub_.subscribe(this, "/preprocessed/image_raw",
      qos.get_rmw_qos_profile());

    sync_ = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
      SyncPolicy(10), cloud_sub_, image_sub_);
    sync_->registerCallback(
      std::bind(&FusionNode::callback, this,
        std::placeholders::_1, std::placeholders::_2));

    pub_cloud_  = this->create_publisher<sensor_msgs::msg::PointCloud2>("/fused_cloud",     qos);
    pub_image_  = this->create_publisher<sensor_msgs::msg::Image>      ("/detection_image", qos);
    pub_markers_= this->create_publisher<visualization_msgs::msg::MarkerArray>("/obstacles",
      rclcpp::QoS(10).reliable());

    RCLCPP_INFO(this->get_logger(),
      "fusion_node prêt | K=[%.1f,%.1f,%.1f,%.1f]", fx_, fy_, cx_, cy_);
  }

private:
  void callback(
    const sensor_msgs::msg::PointCloud2::ConstSharedPtr & cloud_msg,
    const sensor_msgs::msg::Image::ConstSharedPtr        & img_msg)
  {
    // ── Image ROS → OpenCV ────────────────────────────────────────────────
    cv_bridge::CvImagePtr cv_ptr;
    try { cv_ptr = cv_bridge::toCvCopy(img_msg, "bgr8"); }
    catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(this->get_logger(), "cv_bridge: %s", e.what()); return; }
    cv::Mat img = cv_ptr->image.clone();

    // ── Nuage → camera_optical_link ───────────────────────────────────────
    sensor_msgs::msg::PointCloud2 cloud_cam;
    try {
      auto tf = tf_buffer_->lookupTransform(
        cam_frame_, cloud_msg->header.frame_id,
        cloud_msg->header.stamp, rclcpp::Duration::from_seconds(0.15));
      tf2::doTransform(*cloud_msg, cloud_cam, tf);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "TF cam: %s", ex.what()); return; }

    // ── Nuage → base_link (pour clustering métrique) ──────────────────────
    sensor_msgs::msg::PointCloud2 cloud_base_msg;
    try {
      auto tf = tf_buffer_->lookupTransform(
        base_frame_, cloud_msg->header.frame_id,
        cloud_msg->header.stamp, rclcpp::Duration::from_seconds(0.15));
      tf2::doTransform(*cloud_msg, cloud_base_msg, tf);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "TF base: %s", ex.what()); return; }

    pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_cam(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::PointCloud<pcl::PointXYZ>::Ptr pcl_base(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(cloud_cam,       *pcl_cam);
    pcl::fromROSMsg(cloud_base_msg,  *pcl_base);

    // ── Projection + coloration ───────────────────────────────────────────
    pcl::PointCloud<pcl::PointXYZRGB>::Ptr colored(new pcl::PointCloud<pcl::PointXYZRGB>);
    colored->reserve(pcl_cam->size());

    for (size_t i = 0; i < pcl_cam->size() && i < pcl_base->size(); ++i) {
      const auto & pc = pcl_cam->points[i];
      if (pc.z <= 0.01f) continue;

      int u = static_cast<int>(fx_ * pc.x / pc.z + cx_);
      int v = static_cast<int>(fy_ * pc.y / pc.z + cy_);
      if (u < 0 || u >= img_w_ || v < 0 || v >= img_h_) continue;

      cv::Vec3b bgr = img.at<cv::Vec3b>(v, u);

      pcl::PointXYZRGB p;
      p.x = pcl_base->points[i].x;
      p.y = pcl_base->points[i].y;
      p.z = pcl_base->points[i].z;
      p.r = bgr[2]; p.g = bgr[1]; p.b = bgr[0];
      colored->push_back(p);

      // Cercle sur l'image : proche=rouge, loin=vert
      float d = std::sqrt(pc.x*pc.x + pc.y*pc.y + pc.z*pc.z);
      float n = std::min(1.0f, d / 5.0f);
      cv::circle(img, {u, v}, 3,
        cv::Scalar(0, static_cast<int>(n*255), static_cast<int>((1-n)*255)), -1);
    }

    // ── Publier /fused_cloud ──────────────────────────────────────────────
    sensor_msgs::msg::PointCloud2 out_cloud;
    pcl::toROSMsg(*colored, out_cloud);
    out_cloud.header.frame_id = base_frame_;
    out_cloud.header.stamp    = cloud_msg->header.stamp;
    pub_cloud_->publish(out_cloud);

    // ── Publier /detection_image ──────────────────────────────────────────
    pub_image_->publish(
      *cv_bridge::CvImage(img_msg->header, "bgr8", img).toImageMsg());

    // ── Clustering ────────────────────────────────────────────────────────
    if (colored->empty()) return;

    pcl::PointCloud<pcl::PointXYZRGB>::Ptr ds(new pcl::PointCloud<pcl::PointXYZRGB>);
    pcl::VoxelGrid<pcl::PointXYZRGB> vg;
    vg.setInputCloud(colored);
    vg.setLeafSize(0.05f, 0.05f, 0.05f);
    vg.filter(*ds);

    pcl::search::KdTree<pcl::PointXYZRGB>::Ptr tree(
      new pcl::search::KdTree<pcl::PointXYZRGB>);
    tree->setInputCloud(ds);

    std::vector<pcl::PointIndices> clusters;
    pcl::EuclideanClusterExtraction<pcl::PointXYZRGB> ec;
    ec.setClusterTolerance(cl_tol_);
    ec.setMinClusterSize(cl_min_);
    ec.setMaxClusterSize(cl_max_);
    ec.setSearchMethod(tree);
    ec.setInputCloud(ds);
    ec.extract(clusters);

    // ── Publier /obstacles ────────────────────────────────────────────────
    visualization_msgs::msg::MarkerArray ma;
    visualization_msgs::msg::Marker del;
    del.action = visualization_msgs::msg::Marker::DELETEALL;
    ma.markers.push_back(del);

    int id = 0;
    for (const auto & idx : clusters) {
      float xmn=1e9,ymn=1e9,zmn=1e9,xmx=-1e9,ymx=-1e9,zmx=-1e9;
      float xc=0,yc=0,zc=0;
      for (int k : idx.indices) {
        const auto & p = ds->points[k];
        xmn=std::min(xmn,p.x); xmx=std::max(xmx,p.x);
        ymn=std::min(ymn,p.y); ymx=std::max(ymx,p.y);
        zmn=std::min(zmn,p.z); zmx=std::max(zmx,p.z);
        xc+=p.x; yc+=p.y; zc+=p.z;
      }
      float n = static_cast<float>(idx.indices.size());
      xc/=n; yc/=n; zc/=n;

      visualization_msgs::msg::Marker box;
      box.header.frame_id = base_frame_;
      box.header.stamp    = cloud_msg->header.stamp;
      box.ns="obs"; box.id=id++;
      box.type  = visualization_msgs::msg::Marker::CUBE;
      box.action= visualization_msgs::msg::Marker::ADD;
      box.pose.position.x=xc; box.pose.position.y=yc; box.pose.position.z=zc;
      box.pose.orientation.w=1.0;
      box.scale.x=std::max(0.1f,xmx-xmn);
      box.scale.y=std::max(0.1f,ymx-ymn);
      box.scale.z=std::max(0.1f,zmx-zmn);
      box.color.r=1.0f; box.color.g=0.5f; box.color.b=0.0f; box.color.a=0.5f;
      box.lifetime=rclcpp::Duration::from_seconds(0.3);
      ma.markers.push_back(box);

      visualization_msgs::msg::Marker txt;
      txt.header=box.header; txt.ns="lbl"; txt.id=id++;
      txt.type=visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
      txt.action=visualization_msgs::msg::Marker::ADD;
      txt.pose=box.pose; txt.pose.position.z=zmx+0.12f;
      txt.scale.z=0.15f;
      txt.color.r=txt.color.g=txt.color.b=txt.color.a=1.0f;
      char buf[32];
      snprintf(buf,sizeof(buf),"%.2fm",std::sqrt(xc*xc+yc*yc));
      txt.text=buf;
      txt.lifetime=rclcpp::Duration::from_seconds(0.3);
      ma.markers.push_back(txt);
    }
    pub_markers_->publish(ma);

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "%zu pts colorés | %zu obstacles", colored->size(), clusters.size());
  }

  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  message_filters::Subscriber<sensor_msgs::msg::PointCloud2> cloud_sub_;
  message_filters::Subscriber<sensor_msgs::msg::Image>       image_sub_;
  std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> sync_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr        pub_cloud_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr              pub_image_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_markers_;

  std::string cam_frame_, base_frame_;
  int img_w_, img_h_, cl_min_, cl_max_;
  double fx_, fy_, cx_, cy_, cl_tol_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FusionNode>());
  rclcpp::shutdown();
  return 0;
}
