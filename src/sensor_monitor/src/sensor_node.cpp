#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <random>

#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64.hpp"

using namespace std::chrono_literals;

class SensorNode : public rclcpp::Node
{
public:
  SensorNode()
  : Node("sensor_node"),
    generator_(std::random_device{}()),
    noise_(0.0, 0.5),
    count_(0)
  {
    publisher_ = this->create_publisher<std_msgs::msg::Float64>("temperature", 10);

    timer_ = this->create_wall_timer(1s, [this]() { publish_measurement(); });

    RCLCPP_INFO(this->get_logger(), "sensor_node started, publishing on /temperature at 1 Hz");
  }

private:
  void publish_measurement()
  {
    // Προσομοίωση: βάση 28 C, ταλάντωση ±5 C, θόρυβος 0.5 C.
    // Το εύρος (~23-33 C) περνά περιοδικά το όριο των 30 C.
    std_msgs::msg::Float64 msg;
    msg.data = 28.0 + 5.0 * std::sin(0.2 * static_cast<double>(count_)) + noise_(generator_);
    ++count_;

    publisher_->publish(msg);
    RCLCPP_INFO(this->get_logger(), "Published temperature: %.2f C", msg.data);
  }

  rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::mt19937 generator_;
  std::normal_distribution<double> noise_;
  std::uint64_t count_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorNode>());
  rclcpp::shutdown();
  return 0;
}