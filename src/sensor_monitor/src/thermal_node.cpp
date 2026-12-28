#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>

#include "lifecycle_msgs/msg/state.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "sensor_monitor/thermal_model.hpp"
#include "sensor_monitor_interfaces/msg/measurement.hpp"

namespace sensor_monitor
{

using namespace std::chrono_literals;
using nav_msgs::msg::Odometry;
using sensor_monitor_interfaces::msg::Measurement;
using CallbackReturn =
  rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

class ThermalNode : public rclcpp_lifecycle::LifecycleNode
{
public:
  explicit ThermalNode(const rclcpp::NodeOptions & options)
  : rclcpp_lifecycle::LifecycleNode("thermal_node", options)
  {
    
    this->declare_parameter<std::string>("sensor_id", "motor_temp");
    this->declare_parameter<double>("ambient_temp", 25.0);
    this->declare_parameter<double>("heat_gain", 2.4);
    this->declare_parameter<double>("cooling_coeff", 0.1);
    this->declare_parameter<double>("max_linear_speed", 0.5);
    this->declare_parameter<double>("max_angular_speed", 1.0);
    this->declare_parameter<double>("publish_rate_hz", 5.0);
    const bool autostart = this->declare_parameter<bool>("autostart", false);

    
    if (autostart) {
      autostart_timer_ = this->create_wall_timer(
        200ms, [this]() {
          autostart_timer_->cancel();
          run_autostart();
        });
    }

    RCLCPP_INFO(
      this->get_logger(), "thermal_node created (unconfigured%s)",
      autostart ? ", autostart enabled" : "");
  }

  CallbackReturn on_configure(const rclcpp_lifecycle::State &) override
  {
    sensor_id_ = this->get_parameter("sensor_id").as_string();
    const double ambient = this->get_parameter("ambient_temp").as_double();
    const double heat_gain = this->get_parameter("heat_gain").as_double();
    const double cooling = this->get_parameter("cooling_coeff").as_double();
    max_linear_ = this->get_parameter("max_linear_speed").as_double();
    max_angular_ = this->get_parameter("max_angular_speed").as_double();
    const double rate_hz = this->get_parameter("publish_rate_hz").as_double();

    
    if (cooling <= 0.0 || max_linear_ <= 0.0 || max_angular_ <= 0.0 || rate_hz <= 0.0) {
      RCLCPP_ERROR(
        this->get_logger(),
        "Invalid config: cooling_coeff, max_linear_speed, max_angular_speed, "
        "publish_rate_hz must be > 0");
      return CallbackReturn::FAILURE;
    }

    model_ = ThermalModel(ambient, heat_gain, cooling);
    period_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_hz));
    load_ = 0.0;

    publisher_ = this->create_publisher<Measurement>("temperature", 10);
    odom_sub_ = this->create_subscription<Odometry>(
      "odom", 10, [this](const Odometry & msg) {on_odometry(msg);});

    RCLCPP_INFO(
      this->get_logger(), "Configured: ambient=%.1f C, steady state at full load=%.1f C",
      ambient, model_.steady_state(1.0));
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State & state) override
  {

    LifecycleNode::on_activate(state);

    have_last_tick_ = false;  
    timer_ = this->create_wall_timer(period_, [this]() {tick();});
    RCLCPP_INFO(this->get_logger(), "Activated: publishing on /temperature");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_deactivate(const rclcpp_lifecycle::State & state) override
  {
    timer_.reset();
    LifecycleNode::on_deactivate(state);
    RCLCPP_INFO(this->get_logger(), "Deactivated: no longer publishing");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_cleanup(const rclcpp_lifecycle::State &) override
  {
    release_resources();
    RCLCPP_INFO(this->get_logger(), "Cleaned up");
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_shutdown(const rclcpp_lifecycle::State &) override
  {
    release_resources();
    return CallbackReturn::SUCCESS;
  }

private:
  void run_autostart()
  {
    using lifecycle_msgs::msg::State;
    if (this->configure().id() != State::PRIMARY_STATE_INACTIVE) {
      RCLCPP_ERROR(this->get_logger(), "Autostart: configure failed");
      return;
    }
    if (this->activate().id() != State::PRIMARY_STATE_ACTIVE) {
      RCLCPP_ERROR(this->get_logger(), "Autostart: activate failed");
    }
  }

  void release_resources()
  {
    timer_.reset();
    odom_sub_.reset();
    publisher_.reset();
  }

  void on_odometry(const Odometry & msg)
  {
    load_ = std::abs(msg.twist.twist.linear.x) / max_linear_ +
      0.5 * std::abs(msg.twist.twist.angular.z) / max_angular_;
  }

  void tick()
  {

    const rclcpp::Time now = this->now();
    double dt = 0.0;
    if (have_last_tick_) {
      dt = std::clamp((now - last_tick_).seconds(), 0.0, 1.0);
    }
    last_tick_ = now;
    have_last_tick_ = true;

    Measurement msg;
    msg.header.stamp = now;
    msg.sensor_id = sensor_id_;
    msg.value = model_.step(load_, dt);
    msg.unit = "C";
    publisher_->publish(msg);

    RCLCPP_INFO_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000, "load=%.2f temperature=%.2f C", load_,
      msg.value);
  }

  std::string sensor_id_{"motor_temp"};
  double max_linear_{0.5};
  double max_angular_{1.0};
  double load_{0.0};
  ThermalModel model_;
  std::chrono::nanoseconds period_{200ms};

  bool have_last_tick_{false};
  rclcpp::Time last_tick_{0, 0, RCL_ROS_TIME};

  rclcpp_lifecycle::LifecyclePublisher<Measurement>::SharedPtr publisher_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr autostart_timer_;
};

}  // namespace sensor_monitor

RCLCPP_COMPONENTS_REGISTER_NODE(sensor_monitor::ThermalNode)