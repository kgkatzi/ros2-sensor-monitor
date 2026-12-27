#include <cstdint>
#include <cstdio>
#include <memory>
#include <stdexcept>

#include <opencv2/imgproc.hpp>

#include "cv_bridge/cv_bridge.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_monitor_interfaces/msg/detection.hpp"
#include "sensor_monitor_perception/color_detector.hpp"
#include "sensor_msgs/msg/image.hpp"

namespace smp = sensor_monitor_perception;
using sensor_monitor_interfaces::msg::Detection;
using sensor_msgs::msg::Image;

class VisionNode : public rclcpp::Node
{
public:
  VisionNode()
  : Node("vision_node")
  {
    smp::DetectorConfig config;
    config.hue_min = static_cast<int>(this->declare_parameter<std::int64_t>("hue_min", 100));
    config.hue_max = static_cast<int>(this->declare_parameter<std::int64_t>("hue_max", 130));
    config.sat_min = static_cast<int>(this->declare_parameter<std::int64_t>("sat_min", 120));
    config.val_min = static_cast<int>(this->declare_parameter<std::int64_t>("val_min", 50));
    config.min_area_ratio = this->declare_parameter<double>("min_area_ratio", 0.0005);
    config.horizontal_fov_rad = this->declare_parameter<double>("horizontal_fov_rad", 1.047);
    publish_debug_ = this->declare_parameter<bool>("publish_debug", true);

    if (config.hue_min < 0 || config.hue_max > 179 || config.hue_min > config.hue_max) {
      throw std::invalid_argument("hue_min/hue_max must satisfy 0 <= min <= max <= 179");
    }
    if (config.min_area_ratio <= 0.0) {
      throw std::invalid_argument("min_area_ratio must be > 0");
    }
    if (config.horizontal_fov_rad <= 0.0 || config.horizontal_fov_rad >= 3.0) {
      throw std::invalid_argument("horizontal_fov_rad must be in (0, 3)");
    }
    detector_ = smp::ColorDetector(config);

    detection_pub_ = this->create_publisher<Detection>("detection", 10);
    debug_pub_ = this->create_publisher<Image>("camera/debug_image", 10);
    image_sub_ = this->create_subscription<Image>(
      "camera/image_raw", rclcpp::SensorDataQoS(),
      [this](Image::ConstSharedPtr msg) {on_image(msg);});

    RCLCPP_INFO(this->get_logger(), "vision_node started, listening on camera/image_raw");
  }

private:
  void on_image(const Image::ConstSharedPtr & msg)
  {
    cv_bridge::CvImageConstPtr cv_image;
    try {
      
      cv_image = cv_bridge::toCvShare(msg, "bgr8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 5000, "cv_bridge error: %s", e.what());
      return;
    }

    cv::Mat mask;
    const smp::DetectionResult result = detector_.detect(cv_image->image, &mask);

    Detection out;
    out.header = msg->header;
    out.detected = result.found;
    out.bearing = result.bearing;
    out.area_ratio = result.area_ratio;
    out.center_x = result.center_x;
    out.center_y = result.center_y;
    detection_pub_->publish(out);

    if (result.found != was_found_) {
      was_found_ = result.found;
      if (result.found) {
        RCLCPP_INFO(this->get_logger(), "Target acquired");
      } else {
        RCLCPP_INFO(this->get_logger(), "Target lost");
      }
    }


    if (publish_debug_ && debug_pub_->get_subscription_count() > 0) {
      cv::Mat debug = cv_image->image.clone();
      if (result.found) {
        cv::rectangle(debug, result.box, cv::Scalar(0, 255, 0), 2);
        cv::circle(
          debug, cv::Point(static_cast<int>(result.center_x), static_cast<int>(result.center_y)),
          4, cv::Scalar(0, 255, 255), cv::FILLED);
        char text[64];
        std::snprintf(
          text, sizeof(text), "bearing %.2f rad  area %.1f%%", result.bearing,
          100.0 * result.area_ratio);
        cv::putText(
          debug, text, cv::Point(5, 18), cv::FONT_HERSHEY_SIMPLEX, 0.5, cv::Scalar(0, 255, 0), 1);
      }
      debug_pub_->publish(*cv_bridge::CvImage(msg->header, "bgr8", debug).toImageMsg());
    }
  }

  smp::ColorDetector detector_;
  bool publish_debug_{true};
  bool was_found_{false};

  rclcpp::Publisher<Detection>::SharedPtr detection_pub_;
  rclcpp::Publisher<Image>::SharedPtr debug_pub_;
  rclcpp::Subscription<Image>::SharedPtr image_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VisionNode>());
  rclcpp::shutdown();
  return 0;
}