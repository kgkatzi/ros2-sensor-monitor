#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

class MonitorNode : public rclcpp::Node
{
public:
  MonitorNode()
  : Node("monitor_node")
  {
    subscription_ = this->create_subscription<std_msgs::msg::Float64>(
      "temperature", 10,
      [this](const std_msgs::msg::Float64 & msg) { on_temperature(msg.data); });

    RCLCPP_INFO(
      this->get_logger(), "monitor_node started, threshold = %.1f C", kThreshold);
  }

private:
  static constexpr double kThreshold = 30.0;

  void on_temperature(double value)
  {
    if (value > kThreshold) {
      RCLCPP_WARN(
        this->get_logger(), "Temperature too high: %.2f C (threshold %.1f C)",
        value, kThreshold);
    } else {
      RCLCPP_INFO(this->get_logger(), "Temperature OK: %.2f C", value);
    }
  }

  rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr subscription_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MonitorNode>());
  rclcpp::shutdown();
  return 0;
}