#include <cstdint>
#include <memory>
#include <stdexcept>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_monitor_interfaces/msg/detection.hpp"
#include "sensor_monitor_perception/servo_logic.hpp"

namespace smp = sensor_monitor_perception;
using geometry_msgs::msg::Twist;
using sensor_monitor_interfaces::msg::Detection;

class VisualServoNode : public rclcpp::Node
{
public:
  VisualServoNode()
  : Node("visual_servo_node")
  {
    smp::ServoConfig config;
    config.target_area_ratio = this->declare_parameter<double>("target_area_ratio", 0.10);
    config.k_angular = this->declare_parameter<double>("k_angular", 1.5);
    config.max_angular = this->declare_parameter<double>("max_angular", 0.8);
    config.search_angular = this->declare_parameter<double>("search_angular", 0.4);
    config.max_linear = this->declare_parameter<double>("max_linear", 0.2);
    config.align_tolerance = this->declare_parameter<double>("align_tolerance", 0.15);
    config.lost_limit = static_cast<int>(this->declare_parameter<std::int64_t>("lost_limit", 15));

    this->declare_parameter<bool>("enabled", true);

    if (config.target_area_ratio <= 0.0 || config.target_area_ratio >= 1.0) {
      throw std::invalid_argument("target_area_ratio must be in (0, 1)");
    }
    if (config.max_linear < 0.0 || config.max_angular <= 0.0 || config.search_angular < 0.0) {
      throw std::invalid_argument("max_linear, search_angular >= 0 and max_angular > 0 required");
    }
    if (config.lost_limit < 1) {
      throw std::invalid_argument("lost_limit must be >= 1");
    }
    logic_ = smp::ServoLogic(config);

    cmd_pub_ = this->create_publisher<Twist>("cmd_vel_raw", 10);
    detection_sub_ = this->create_subscription<Detection>(
      "detection", 10, [this](const Detection & msg) {on_detection(msg);});

    RCLCPP_INFO(this->get_logger(), "visual_servo_node started, publishing on cmd_vel_raw");
  }

private:
  void on_detection(const Detection & msg)
  {
    
    if (!this->get_parameter("enabled").as_bool()) {
      return;
    }

    const smp::Observation obs{msg.detected, msg.bearing, msg.area_ratio};
    const smp::Command cmd = logic_.update(obs);

    Twist twist;
    twist.linear.x = cmd.linear;
    twist.angular.z = cmd.angular;
    cmd_pub_->publish(twist);

    const smp::ServoState state = logic_.state();
    if (state != last_state_) {
      RCLCPP_INFO(
        this->get_logger(), "Servo state: %s -> %s", smp::to_string(last_state_),
        smp::to_string(state));
      last_state_ = state;
    }
  }

  smp::ServoLogic logic_;
  smp::ServoState last_state_{smp::ServoState::kSearch};

  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<Detection>::SharedPtr detection_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<VisualServoNode>());
  rclcpp::shutdown();
  return 0;
}