#include <chrono>
#include <cmath>
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <vector>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

struct Waypoint
{
  double x;
  double y;
  double yaw;
};

class PatrolNode : public rclcpp::Node
{
public:
  PatrolNode()
  : Node("patrol_node")
  {

    const std::vector<double> flat =
      this->declare_parameter<std::vector<double>>("waypoints", std::vector<double>{});
    loop_ = this->declare_parameter<bool>("loop", true);
    retry_delay_s_ = this->declare_parameter<double>("retry_delay_s", 5.0);

    if (flat.empty() || flat.size() % 3 != 0) {
      throw std::invalid_argument("waypoints must be a non-empty flat list [x, y, yaw, ...]");
    }
    if (retry_delay_s_ <= 0.0) {
      throw std::invalid_argument("retry_delay_s must be > 0");
    }
    for (std::size_t i = 0; i < flat.size(); i += 3) {
      waypoints_.push_back({flat[i], flat[i + 1], flat[i + 2]});
    }

    client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
    timer_ = this->create_wall_timer(1s, [this]() {wait_for_server();});

    RCLCPP_INFO(
      this->get_logger(), "patrol_node started with %zu waypoints (loop=%s)",
      waypoints_.size(), loop_ ? "true" : "false");
  }

private:
  void wait_for_server()
  {
    if (!client_->action_server_is_ready()) {
      RCLCPP_INFO(this->get_logger(), "Waiting for the navigate_to_pose action server...");
      return;
    }
    timer_->cancel();
    send_goal();
  }

  void send_goal()
  {
    const Waypoint & wp = waypoints_[index_];

    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = this->now();
    goal.pose.pose.position.x = wp.x;
    goal.pose.pose.position.y = wp.y;

    goal.pose.pose.orientation.z = std::sin(wp.yaw / 2.0);
    goal.pose.pose.orientation.w = std::cos(wp.yaw / 2.0);

    rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
    options.goal_response_callback = [this](GoalHandle::SharedPtr handle) {
        if (!handle) {
          RCLCPP_ERROR(this->get_logger(), "Goal %zu was rejected", index_);
          schedule_retry();
        }
      };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
        on_result(result);
      };

    RCLCPP_INFO(
      this->get_logger(), "Going to waypoint %zu: (%.2f, %.2f, yaw %.2f)",
      index_, wp.x, wp.y, wp.yaw);
    client_->async_send_goal(goal, options);
  }

  void on_result(const GoalHandle::WrappedResult & result)
  {
    if (result.code != rclcpp_action::ResultCode::SUCCEEDED) {
      RCLCPP_WARN(
        this->get_logger(), "Waypoint %zu failed (result code %d)",
        index_, static_cast<int>(result.code));
      schedule_retry();
      return;
    }

    RCLCPP_INFO(this->get_logger(), "Reached waypoint %zu", index_);
    ++index_;
    if (index_ >= waypoints_.size()) {
      if (!loop_) {
        RCLCPP_INFO(this->get_logger(), "Patrol finished");
        rclcpp::shutdown();
        return;
      }
      index_ = 0;
    }
    send_goal();
  }


  void schedule_retry()
  {
    RCLCPP_WARN(
      this->get_logger(), "Retrying waypoint %zu in %.1f s", index_, retry_delay_s_);
    timer_ = this->create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(retry_delay_s_)),
      [this]() {
        timer_->cancel();
        send_goal();
      });
  }

  std::vector<Waypoint> waypoints_;
  std::size_t index_{0};
  bool loop_{true};
  double retry_delay_s_{5.0};

  rclcpp_action::Client<NavigateToPose>::SharedPtr client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PatrolNode>());
  rclcpp::shutdown();
  return 0;
}