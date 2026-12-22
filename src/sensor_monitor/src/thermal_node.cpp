#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_monitor/thermal_model.hpp"
#include "sensor_monitor_interfaces/msg/measurement.hpp"

using nav_msgs::msg::Odometry;
using sensor_monitor_interfaces::msg::Measurement;

class ThermalNode : public rclcpp::Node
{
public:
  ThermalNode()
  : Node("thermal_node")
  {
    sensor_id_ = this->declare_parameter<std::string>("sensor_id", "motor_temp");
    const double ambient = this->declare_parameter<double>("ambient_temp", 25.0);
    const double heat_gain = this->declare_parameter<double>("heat_gain", 2.4);
    const double cooling = this->declare_parameter<double>("cooling_coeff", 0.1);
    max_linear_ = this->declare_parameter<double>("max_linear_speed", 0.5);
    max_angular_ = this->declare_parameter<double>("max_angular_speed", 1.0);
    const double rate_hz = this->declare_parameter<double>("publish_rate_hz", 5.0);

    if (cooling <= 0.0 || max_linear_ <= 0.0 || max_angular_ <= 0.0 || rate_hz <= 0.0) {
      throw std::invalid_argument(
        "cooling_coeff, max_linear_speed, max_angular_speed, publish_rate_hz must be > 0");
    }
    model_ = sensor_monitor::ThermalModel(ambient, heat_gain, cooling);

    publisher_ = this->create_publisher<Measurement>("temperature", 10);
    odom_sub_ = this->create_subscription<Odometry>(
      "odom", 10, [this](const Odometry & msg) {on_odometry(msg);});

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_hz));
    timer_ = this->create_wall_timer(period, [this]() {tick();});

    RCLCPP_INFO(
      this->get_logger(), "thermal_node started: ambient=%.1f C, steady state at full load=%.1f C",
      ambient, model_.steady_state(1.0));
  }

private:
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

  std::string sensor_id_;
  double max_linear_{0.5};
  double max_angular_{1.0};
  double load_{0.0};
  sensor_monitor::ThermalModel model_;

  bool have_last_tick_{false};
  rclcpp::Time last_tick_{0, 0, RCL_ROS_TIME};

  rclcpp::Publisher<Measurement>::SharedPtr publisher_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ThermalNode>());
  rclcpp::shutdown();
  return 0;
}