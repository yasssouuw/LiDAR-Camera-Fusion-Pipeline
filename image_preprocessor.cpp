#include <memory>
#include <string>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "cv_bridge/cv_bridge.hpp"
#include "opencv2/opencv.hpp"

class ImagePreprocessor : public rclcpp::Node
{
public:
  ImagePreprocessor() : Node("image_preprocessor")
  {
    this->declare_parameter<std::string>("input_topic",  "/camera/image_raw");
    this->declare_parameter<std::string>("output_topic", "/preprocessed/image_raw");
    this->declare_parameter<int>("output_width",  640);
    this->declare_parameter<int>("output_height", 480);

    auto in  = this->get_parameter("input_topic").as_string();
    auto out = this->get_parameter("output_topic").as_string();
    out_w_   = this->get_parameter("output_width").as_int();
    out_h_   = this->get_parameter("output_height").as_int();

    // QoS BEST_EFFORT pour correspondre à Gazebo
    auto qos = rclcpp::QoS(rclcpp::KeepLast(10))
      .reliability(rclcpp::ReliabilityPolicy::BestEffort)
      .durability(rclcpp::DurabilityPolicy::Volatile);

    sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      in, qos,
      std::bind(&ImagePreprocessor::callback, this, std::placeholders::_1));
    pub_ = this->create_publisher<sensor_msgs::msg::Image>(out, qos);

    RCLCPP_INFO(this->get_logger(), "image_preprocessor: %s → %s",
      in.c_str(), out.c_str());
  }

private:
  void callback(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_WARN(this->get_logger(), "cv_bridge: %s", e.what());
      return;
    }
    cv::Mat img = cv_ptr->image;
    if (img.cols != out_w_ || img.rows != out_h_)
      cv::resize(img, img, cv::Size(out_w_, out_h_));
    pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", img).toImageMsg());
  }

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr    pub_;
  int out_w_, out_h_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ImagePreprocessor>());
  rclcpp::shutdown();
  return 0;
}
