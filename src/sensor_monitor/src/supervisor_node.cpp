#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_monitor/safety_logic.hpp"
#include "sensor_monitor_interfaces/msg/measurement.hpp"
#include "sensor_monitor_interfaces/msg/safety_state.hpp"
#include "sensor_monitor_interfaces/srv/reset_fault.hpp"

using geometry_msgs::msg::Twist;
using sensor_monitor::State;
using sensor_monitor_interfaces::msg::Measurement;
using sensor_monitor_interfaces::msg::SafetyState;
using sensor_monitor_interfaces::srv::ResetFault;

class SupervisorNode : public rclcpp::Node
{
public:
  SupervisorNode()
  : Node("supervisor_node")
  {
    const double warn = this->declare_parameter<double>("warn_threshold", 30.0);
    const double fault = this->declare_parameter<double>("fault_threshold", 35.0);
    const int fault_count =
      static_cast<int>(this->declare_parameter<std::int64_t>("fault_count", 3));
    warning_speed_scale_ = this->declare_parameter<double>("warning_speed_scale", 0.5);

    if (fault <= warn) {
      throw std::invalid_argument("fault_threshold must be greater than warn_threshold");
    }
    if (fault_count < 1) {
      throw std::invalid_argument("fault_count must be >= 1");
    }
    logic_ = sensor_monitor::SafetyLogic(warn, fault, fault_count);

    // Latched topic: όποιος κάνει subscribe αργότερα παίρνει αμέσως την τελευταία κατάσταση.
    state_pub_ = this->create_publisher<SafetyState>(
      "safety_state", rclcpp::QoS(1).reliable().transient_local());
    cmd_pub_ = this->create_publisher<Twist>("cmd_vel", 10);

    measurement_sub_ = this->create_subscription<Measurement>(
      "temperature", 10, [this](const Measurement & msg) {on_measurement(msg);});
    cmd_sub_ = this->create_subscription<Twist>(
      "cmd_vel_raw", 10, [this](const Twist & msg) {cmd_pub_->publish(filter(msg));});

    reset_srv_ = this->create_service<ResetFault>(
      "reset_fault",
      [this](const std::shared_ptr<ResetFault::Request>,
      std::shared_ptr<ResetFault::Response> response) {on_reset(*response);});

    publish_state("supervisor started");
    RCLCPP_INFO(
      this->get_logger(), "supervisor_node started: warn=%.1f fault=%.1f (x%d)",
      warn, fault, fault_count);
  }

private:
  void on_measurement(const Measurement & msg)
  {
    const State before = logic_.state();
    const State after = logic_.update(msg.value);
    if (after == before) {
      return;
    }

    const std::string reason = std::string(msg.sensor_id) + " = " + std::to_string(msg.value) +
      " " + msg.unit;
    RCLCPP_WARN(
      this->get_logger(), "State change: %s -> %s (%s)",
      sensor_monitor::to_string(before), sensor_monitor::to_string(after), reason.c_str());
    publish_state(reason);

    if (after == State::kFault) {
      cmd_pub_->publish(Twist());  // άμεση εντολή μηδενικής ταχύτητας
    }
  }

  void on_reset(ResetFault::Response & response)
  {
    if (logic_.state() != State::kFault) {
      response.success = false;
      response.message = "Not in FAULT state";
    } else if (logic_.reset()) {
      response.success = true;
      response.message = "Fault cleared";
      publish_state("fault reset by operator");
      RCLCPP_INFO(this->get_logger(), "Fault cleared by operator");
    } else {
      response.success = false;
      response.message = "Cannot reset: last measurement still above warn threshold";
    }
  }

  Twist filter(const Twist & in) const
  {
    Twist out;  // τα ROS messages αρχικοποιούνται με μηδενικά
    switch (logic_.state()) {
      case State::kOk:
        out = in;
        break;
      case State::kWarning:
        out = in;
        out.linear.x *= warning_speed_scale_;
        out.angular.z *= warning_speed_scale_;
        break;
      case State::kFault:
        break;  // μηδενική κίνηση
    }
    return out;
  }

  void publish_state(const std::string & reason)
  {
    SafetyState msg;
    msg.header.stamp = this->now();
    msg.state = static_cast<std::uint8_t>(logic_.state());
    msg.reason = reason;
    state_pub_->publish(msg);
  }

  sensor_monitor::SafetyLogic logic_;
  double warning_speed_scale_{0.5};

  rclcpp::Publisher<SafetyState>::SharedPtr state_pub_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<Measurement>::SharedPtr measurement_sub_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
  rclcpp::Service<ResetFault>::SharedPtr reset_srv_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SupervisorNode>());
  rclcpp::shutdown();
  return 0;
}