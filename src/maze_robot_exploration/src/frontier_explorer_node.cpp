#include "maze_robot_exploration/frontier_explorer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <unordered_map>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2/LinearMath/Quaternion.h"
#include "tf2/time.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

using namespace std::chrono_literals;
using NavigateToPose = nav2_msgs::action::NavigateToPose;
using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

class FrontierExplorerNode : public rclcpp::Node
{
public:
  FrontierExplorerNode() : rclcpp::Node("frontier_explorer_node")
  {
    declare_parameter("map_topic", "/map");
    declare_parameter("robot_base_frame", "base_footprint");
    declare_parameter("exploration_frequency_hz", 1.0);
    declare_parameter("suppression_seconds", 30.0);

    map_topic_ = get_parameter("map_topic").as_string();
    robot_base_frame_ = get_parameter("robot_base_frame").as_string();
    suppression_sec_ = get_parameter("suppression_seconds").as_double();
    const double hz = get_parameter("exploration_frequency_hz").as_double();

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    rclcpp::QoS map_qos(10);
    map_qos.transient_local();
    map_qos.reliable();
    map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
      map_topic_, map_qos,
      [this](nav_msgs::msg::OccupancyGrid::SharedPtr msg) { latest_map_ = msg; });

    action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    const auto period = std::chrono::duration<double>(1.0 / std::max(0.1, hz));
    timer_ = create_wall_timer(
      std::chrono::duration_cast<std::chrono::nanoseconds>(period),
      [this]() { onTimer(); });

    RCLCPP_INFO(get_logger(), "Frontier explorer started, map topic=%s", map_topic_.c_str());
  }

private:
  void onTimer()
  {
    if (goal_in_flight_) return;
    if (!latest_map_ || latest_map_->data.empty()) return;
    if (!action_client_->wait_for_action_server(0ms)) return;

    double rx, ry;
    if (!getRobotPose(rx, ry)) return;
    auto cand = explorer_.selectNextTarget(*latest_map_, rx, ry, suppressed_);
    if (!cand) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 5000,
                           "No frontier candidates available");
      return;
    }
    sendGoal(*cand);
  }

  bool getRobotPose(double & x, double & y)
  {
    try {
      auto tf = tf_buffer_->lookupTransform(
        "map", robot_base_frame_, tf2::TimePointZero,
        tf2::durationFromSec(0.1));
      x = tf.transform.translation.x;
      y = tf.transform.translation.y;
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "TF lookup failed: %s", ex.what());
      return false;
    }
  }

  void sendGoal(const maze_robot_exploration::Candidate & cand)
  {
    NavigateToPose::Goal goal;
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = now();
    goal.pose.pose.position.x = cand.x;
    goal.pose.pose.position.y = cand.y;
    tf2::Quaternion q;
    q.setRPY(0, 0, cand.yaw);
    goal.pose.pose.orientation.x = q.x();
    goal.pose.pose.orientation.y = q.y();
    goal.pose.pose.orientation.z = q.z();
    goal.pose.pose.orientation.w = q.w();

    auto options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    options.goal_response_callback = [this](const GoalHandle::SharedPtr & gh) {
      if (!gh) { goal_in_flight_ = false; return; }
      goal_in_flight_ = true;
    };
    options.result_callback = [this, cand](const GoalHandle::WrappedResult & res) {
      goal_in_flight_ = false;   // 无论成功失败都必须清
      if (res.code != rclcpp_action::ResultCode::SUCCEEDED) {
        double until = (now() + rclcpp::Duration::from_seconds(suppression_sec_)).seconds();
        suppressed_[cand.cell_idx] = until;
        RCLCPP_WARN(get_logger(),
                    "Navigation to frontier (%d) failed, suppress %.1fs",
                    cand.cell_idx, suppression_sec_);
      } else {
        RCLCPP_INFO(get_logger(), "Frontier (%d) reached", cand.cell_idx);
      }
    };

    RCLCPP_INFO(get_logger(), "Sending goal: (%.2f, %.2f) yaw=%.2f bfs=%d cluster=%d",
                cand.x, cand.y, cand.yaw, cand.bfs_dist, cand.cluster_size);
    action_client_->async_send_goal(goal, options);
  }

  std::string map_topic_;
  std::string robot_base_frame_;
  double suppression_sec_ = 30.0;

  nav_msgs::msg::OccupancyGrid::SharedPtr latest_map_;
  bool goal_in_flight_ = false;
  std::unordered_map<int, double> suppressed_;

  maze_robot_exploration::FrontierExplorer explorer_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FrontierExplorerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}