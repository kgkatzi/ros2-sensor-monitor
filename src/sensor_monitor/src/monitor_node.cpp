#include <memory>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_monitor_interfaces/msg/measurement.hpp"

namespace sensor_monitor
{

using sensor_monitor_interfaces::msg::Measurement;

class MonitorNode : public rclcpp::Node
{
public:
  explicit MonitorNode(const rclcpp::NodeOptions & options)
  : Node("monitor_node", options)
  {
    threshold_ = this->declare_parameter<double>("threshold", 30.0);

    subscription_ = this->create_subscription<Measurement>(
      "temperature", 10,
      [this](const Measurement & msg) {on_measurement(msg);});

    RCLCPP_INFO(this->get_logger(), "monitor_node started, threshold = %.1f", threshold_);
  }

private:
  void on_measurement(const Measurement & msg)
  {
    if (msg.value > threshold_) {
      RCLCPP_WARN(
        this->get_logger(), "%s too high: %.2f %s (threshold %.1f)",
        msg.sensor_id.c_str(), msg.value, msg.unit.c_str(), threshold_);
    } else {
      RCLCPP_INFO(
        this->get_logger(), "%s OK: %.2f %s",
        msg.sensor_id.c_str(), msg.value, msg.unit.c_str());
    }
  }

  double threshold_;
  rclcpp::Subscription<Measurement>::SharedPtr subscription_;
};

}  // namespace sensor_monitor

RCLCPP_COMPONENTS_REGISTER_NODE(sensor_monitor::MonitorNode)