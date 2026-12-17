#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_monitor_interfaces/msg/measurement.hpp"

using sensor_monitor_interfaces::msg::Measurement;

class SensorNode : public rclcpp::Node
{
public:
  SensorNode()
  : Node("sensor_node"),
    generator_(std::random_device{}()),
    count_(0)
  {
    sensor_id_ = this->declare_parameter<std::string>("sensor_id", "temp_1");
    const double rate_hz = this->declare_parameter<double>("publish_rate_hz", 1.0);
    // Αυτά τα parameters διαβάζονται σε κάθε tick, άρα αλλάζουν ζωντανά με `ros2 param set`.
    this->declare_parameter<double>("base_value", 28.0);
    this->declare_parameter<double>("amplitude", 5.0);
    this->declare_parameter<double>("noise_stddev", 0.5);

    if (rate_hz <= 0.0) {
      throw std::invalid_argument("publish_rate_hz must be > 0");
    }

    publisher_ = this->create_publisher<Measurement>("temperature", 10);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate_hz));
    timer_ = this->create_wall_timer(period, [this]() { publish_measurement(); });

    RCLCPP_INFO(
      this->get_logger(), "sensor_node '%s' started, %.2f Hz", sensor_id_.c_str(), rate_hz);
  }

private:
  void publish_measurement()
  {
    const double base = this->get_parameter("base_value").as_double();
    const double amplitude = this->get_parameter("amplitude").as_double();
    // Η normal_distribution απαιτεί stddev > 0.
    const double stddev = std::max(this->get_parameter("noise_stddev").as_double(), 1e-9);
    std::normal_distribution<double> noise(0.0, stddev);

    Measurement msg;
    msg.header.stamp = this->now();
    msg.sensor_id = sensor_id_;
    msg.value = base + amplitude * std::sin(0.2 * static_cast<double>(count_)) + noise(generator_);
    msg.unit = "C";
    ++count_;

    publisher_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Published %s: %.2f %s", sensor_id_.c_str(), msg.value, msg.unit.c_str());
  }

  std::string sensor_id_;
  rclcpp::Publisher<Measurement>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mt19937 generator_;
  std::uint64_t count_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorNode>());
  rclcpp::shutdown();
  return 0;
}