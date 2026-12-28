#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_monitor/safety_logic.hpp"
#include "sensor_monitor_interfaces/msg/measurement.hpp"
#include "sensor_monitor_interfaces/msg/safety_state.hpp"
#include "sensor_monitor_interfaces/srv/reset_fault.hpp"

namespace sensor_monitor
{

using namespace std::chrono_literals;
using geometry_msgs::msg::Twist;
using sensor_monitor_interfaces::msg::Measurement;
using sensor_monitor_interfaces::msg::SafetyState;
using sensor_monitor_interfaces::srv::ResetFault;

class SupervisorNode : public rclcpp::Node
{
public:
  explicit SupervisorNode(const rclcpp::NodeOptions & options)
  : Node("supervisor_node", options)
  {
    const double warn = this->declare_parameter<double>("warn_threshold", 30.0);
    const double fault = this->declare_parameter<double>("fault_threshold", 35.0);
    const int fault_count =
      static_cast<int>(this->declare_parameter<std::int64_t>("fault_count", 3));
    const double hysteresis = this->declare_parameter<double>("hysteresis", 1.0);
    warning_speed_scale_ = this->declare_parameter<double>("warning_speed_scale", 0.5);
    cmd_timeout_s_ = this->declare_parameter<double>("cmd_timeout_s", 0.5);
    sensor_timeout_s_ = this->declare_parameter<double>("sensor_timeout_s", 2.0);
    const double rate_hz = this->declare_parameter<double>("cmd_publish_rate_hz", 20.0);

    if (fault <= warn) {
      throw std::invalid_argument("fault_threshold must be greater than warn_threshold");
    }
    if (fault_count < 1) {
      throw std::invalid_argument("fault_count must be >= 1");
    }
    if (hysteresis < 0.0) {
      throw std::invalid_argument("hysteresis must be >= 0");
    }
    if (cmd_timeout_s_ <= 0.0 || sensor_timeout_s_ <= 0.0 || rate_hz <= 0.0) {
      throw std::invalid_argument(
        "cmd_timeout_s, sensor_timeout_s and cmd_publish_rate_hz must be > 0");
    }
    logic_ = SafetyLogic(warn, fault, fault_count, hysteresis);

    state_pub_ = this->create_publisher<SafetyState>(
      "safety_state", rclcpp::QoS(1).reliable().transient_local());
    cmd_pub_ = this->create_publisher<Twist>("cmd_vel_safe", 10);

    measurement_sub_ = this->create_subscription<Measurement>(
      "temperature", 10, [this](const Measurement & msg) {on_measurement(msg);});

    cmd_sub_ = this->create_subscription<Twist>(
      "cmd_vel_raw", 10, [this](const Twist & msg) {
        last_cmd_ = msg;
        last_cmd_time_ = this->now();
        have_cmd_ = true;
      });

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_hz));
    cmd_timer_ = this->create_wall_timer(period, [this]() {publish_command();});
    watchdog_timer_ = this->create_wall_timer(100ms, [this]() {check_sensor();});

    reset_srv_ = this->create_service<ResetFault>(
      "reset_fault",
      [this](const std::shared_ptr<ResetFault::Request>,
      std::shared_ptr<ResetFault::Response> response) {on_reset(*response);});

    updater_.setHardwareID("motor_driver");
    updater_.add("safety_supervisor", this, &SupervisorNode::produce_diagnostics);

    publish_state("supervisor started");
    RCLCPP_INFO(
      this->get_logger(),
      "supervisor_node started: warn=%.1f fault=%.1f (x%d) hysteresis=%.1f, "
      "cmd timeout=%.2f s, sensor timeout=%.2f s",
      warn, fault, fault_count, hysteresis, cmd_timeout_s_, sensor_timeout_s_);
  }

private:

  void publish_command()
  {
    const bool fresh =
      have_cmd_ && (this->now() - last_cmd_time_).seconds() <= cmd_timeout_s_;
    cmd_pub_->publish(fresh ? filter(last_cmd_) : Twist());
  }

  void on_measurement(const Measurement & msg)
  {
    last_value_ = msg.value;
    ++received_;
    last_measurement_time_ = this->now();
    armed_ = true;           
    sensor_stale_ = false;

    const State before = logic_.state();
    const State after = logic_.update(msg.value);
    if (after == before) {
      return;
    }

    const std::string reason = std::string(msg.sensor_id) + " = " + std::to_string(msg.value) +
      " " + msg.unit;
    on_state_change(before, after, reason);
  }


  void check_sensor()
  {
    if (!armed_ || sensor_stale_) {
      return;
    }
    if ((this->now() - last_measurement_time_).seconds() <= sensor_timeout_s_) {
      return;
    }
    sensor_stale_ = true;
    RCLCPP_ERROR(
      this->get_logger(), "No /temperature data for more than %.1f s", sensor_timeout_s_);

    const State before = logic_.state();
    logic_.force_fault();
    if (before != State::kFault) {
      on_state_change(before, State::kFault, "sensor timeout");
    }
  }

  void on_state_change(State before, State after, const std::string & reason)
  {
    RCLCPP_WARN(
      this->get_logger(), "State change: %s -> %s (%s)",
      to_string(before), to_string(after), reason.c_str());
    publish_state(reason);
    if (after == State::kFault) {
      cmd_pub_->publish(Twist());  
    }
  }

  void on_reset(ResetFault::Response & response)
  {
    if (logic_.state() != State::kFault) {
      response.success = false;
      response.message = "Not in FAULT state";
    } else if (sensor_stale_) {
      response.success = false;
      response.message = "Cannot reset: sensor data is stale";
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
    Twist out;  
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
        break; 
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


  void produce_diagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    using diagnostic_msgs::msg::DiagnosticStatus;

    if (sensor_stale_) {
      stat.summary(DiagnosticStatus::ERROR, "sensor data stale");
    } else if (!armed_) {
      stat.summary(DiagnosticStatus::WARN, "no sensor data yet");
    } else {
      switch (logic_.state()) {
        case State::kOk:
          stat.summary(DiagnosticStatus::OK, "OK");
          break;
        case State::kWarning:
          stat.summary(DiagnosticStatus::WARN, "motor temperature high, speed limited");
          break;
        case State::kFault:
          stat.summary(DiagnosticStatus::ERROR, "FAULT: robot stopped");
          break;
      }
    }
    stat.add("state", to_string(logic_.state()));
    stat.add("measurements_received", received_);
    if (armed_) {
      stat.add("last_value", last_value_);
      stat.add("seconds_since_measurement", (this->now() - last_measurement_time_).seconds());
    }
  }

  SafetyLogic logic_;
  double warning_speed_scale_{0.5};
  double cmd_timeout_s_{0.5};
  double sensor_timeout_s_{2.0};

  Twist last_cmd_;
  bool have_cmd_{false};
  rclcpp::Time last_cmd_time_{0, 0, RCL_ROS_TIME};

  bool armed_{false};
  bool sensor_stale_{false};
  double last_value_{0.0};
  std::uint64_t received_{0};
  rclcpp::Time last_measurement_time_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<SafetyState>::SharedPtr state_pub_;
  rclcpp::Publisher<Twist>::SharedPtr cmd_pub_;
  rclcpp::Subscription<Measurement>::SharedPtr measurement_sub_;
  rclcpp::Subscription<Twist>::SharedPtr cmd_sub_;
  rclcpp::TimerBase::SharedPtr cmd_timer_;
  rclcpp::TimerBase::SharedPtr watchdog_timer_;
  rclcpp::Service<ResetFault>::SharedPtr reset_srv_;
  diagnostic_updater::Updater updater_{this};
};

}  
RCLCPP_COMPONENTS_REGISTER_NODE(sensor_monitor::SupervisorNode)