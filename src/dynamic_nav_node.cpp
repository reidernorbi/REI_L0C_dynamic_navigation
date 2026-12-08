#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "tf2/LinearMath/Quaternion.h"

using namespace std::chrono_literals;

struct Waypoint
{
  std::string name;
  double x;
  double y;
  double yaw;
};

class DynamicNavNode : public rclcpp::Node
{
public:
  using NavigateToPose = nav2_msgs::action::NavigateToPose;
  using GoalHandleNavigateToPose = rclcpp_action::ClientGoalHandle<NavigateToPose>;

  DynamicNavNode()
  : Node("dynamic_nav_node"),
    current_wp_idx_(0),
    goal_active_(false),
    server_announced_(false),
    retry_count_(0)
  {
    this->declare_parameter<double>("goal_a_x", -3.5);
    this->declare_parameter<double>("goal_a_y", 0.0);
    this->declare_parameter<double>("goal_a_yaw", 0.0);
    this->declare_parameter<double>("goal_b_x", 3.5);
    this->declare_parameter<double>("goal_b_y", 0.0);
    this->declare_parameter<double>("goal_b_yaw", 0.0);
    this->declare_parameter<bool>("return_to_start", true);
    this->declare_parameter<int>("max_retries", 3);

    buildMissionWaypoints();

    action_client_ = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");

    startup_timer_ = this->create_wall_timer(
      1000ms, std::bind(&DynamicNavNode::checkAndStartMission, this));

    RCLCPP_INFO(this->get_logger(), "DynamicNavNode inicializalva. Varakozas a Nav2 Action Serverre...");
  }

private:
  void buildMissionWaypoints()
  {
    const double ax = this->get_parameter("goal_a_x").as_double();
    const double ay = this->get_parameter("goal_a_y").as_double();
    const double ayaw = this->get_parameter("goal_a_yaw").as_double();

    const double bx = this->get_parameter("goal_b_x").as_double();
    const double by = this->get_parameter("goal_b_y").as_double();
    const double byaw = this->get_parameter("goal_b_yaw").as_double();

    const bool return_to_start = this->get_parameter("return_to_start").as_bool();

    waypoints_.push_back({"B celpont (Arena jobb oldal)", bx, by, byaw});
    if (return_to_start) {
      waypoints_.push_back({"A kiindulasi pont (Arena bal oldal)", ax, ay, ayaw});
    }
  }

  void checkAndStartMission()
  {
    if (goal_active_ || current_wp_idx_ >= waypoints_.size()) {
      return;
    }

    if (!action_client_->action_server_is_ready()) {
      if (!server_announced_) {
        RCLCPP_INFO(this->get_logger(), "Nav2 /navigate_to_pose szerver meg nem aktiv, varakozas...");
        server_announced_ = true;
      }
      return;
    }

    startup_timer_->cancel();
    sendNextWaypoint();
  }

  void sendNextWaypoint()
  {
    if (current_wp_idx_ >= waypoints_.size()) {
      RCLCPP_INFO(this->get_logger(), "KULDETES TELJESITVE: Minden celpont sikeresen elerve!");
      return;
    }

    const auto & wp = waypoints_[current_wp_idx_];

    auto goal_msg = NavigateToPose::Goal();
    goal_msg.pose.header.frame_id = "map";
    goal_msg.pose.header.stamp = this->now();
    goal_msg.pose.pose.position.x = wp.x;
    goal_msg.pose.pose.position.y = wp.y;
    goal_msg.pose.pose.position.z = 0.0;

    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, wp.yaw);
    goal_msg.pose.pose.orientation.x = q.x();
    goal_msg.pose.pose.orientation.y = q.y();
    goal_msg.pose.pose.orientation.z = q.z();
    goal_msg.pose.pose.orientation.w = q.w();

    RCLCPP_INFO(
      this->get_logger(),
      "Celpont kuldese [%zu/%zu]: %s (x=%.2f, y=%.2f)",
      current_wp_idx_ + 1, waypoints_.size(), wp.name.c_str(), wp.x, wp.y);

    auto send_goal_options = rclcpp_action::Client<NavigateToPose>::SendGoalOptions();
    send_goal_options.goal_response_callback =
      std::bind(&DynamicNavNode::goalResponseCallback, this, std::placeholders::_1);
    send_goal_options.feedback_callback =
      std::bind(&DynamicNavNode::feedbackCallback, this, std::placeholders::_1, std::placeholders::_2);
    send_goal_options.result_callback =
      std::bind(&DynamicNavNode::resultCallback, this, std::placeholders::_1);

    goal_active_ = true;
    mission_start_time_ = this->now();
    action_client_->async_send_goal(goal_msg, send_goal_options);
  }

  void goalResponseCallback(const GoalHandleNavigateToPose::SharedPtr & goal_handle)
  {
    if (!goal_handle) {
      RCLCPP_ERROR(this->get_logger(), "A Nav2 elutasitotta a celpontot!");
      goal_active_ = false;
      return;
    }
    RCLCPP_INFO(this->get_logger(), "Celpont elfogadva, dinamikus utvonaltervezes elindult.");
  }

  void feedbackCallback(
    GoalHandleNavigateToPose::SharedPtr,
    const std::shared_ptr<const NavigateToPose::Feedback> feedback)
  {
    RCLCPP_INFO_THROTTLE(
      this->get_logger(),
      *this->get_clock(),
      2000,
      "Haladas [%s] -> Hatralevo tavolsag: %.2f m",
      waypoints_[current_wp_idx_].name.c_str(),
      feedback->distance_remaining);
  }

  void resultCallback(const GoalHandleNavigateToPose::WrappedResult & result)
  {
    goal_active_ = false;
    const double elapsed = (this->now() - mission_start_time_).seconds();

    switch (result.code) {
      case rclcpp_action::ResultCode::SUCCEEDED:
        RCLCPP_INFO(
          this->get_logger(),
          "SIKER: %s elerve %.1f masodperc alatt!",
          waypoints_[current_wp_idx_].name.c_str(), elapsed);
        retry_count_ = 0;
        current_wp_idx_++;
        sendNextWaypoint();
        break;

      case rclcpp_action::ResultCode::ABORTED:
        retry_count_++;
        if (retry_count_ <= this->get_parameter("max_retries").as_int()) {
          RCLCPP_WARN(
            this->get_logger(),
            "Navigacio megszakadt (dinamikus akadaly miatt). Ujraprobalas (%d/%ld)...",
            retry_count_, this->get_parameter("max_retries").as_int());
          sendNextWaypoint();
        } else {
          RCLCPP_ERROR(this->get_logger(), "A celpont elerese tobb probalkozas utan sem sikerult.");
        }
        break;

      case rclcpp_action::ResultCode::CANCELED:
        RCLCPP_WARN(this->get_logger(), "A navigacios celpont torolve lett.");
        break;

      default:
        RCLCPP_ERROR(this->get_logger(), "Ismeretlen Action eredmenykod.");
        break;
    }
  }

  rclcpp_action::Client<NavigateToPose>::SharedPtr action_client_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  std::vector<Waypoint> waypoints_;
  size_t current_wp_idx_;
  bool goal_active_;
  bool server_announced_;
  int retry_count_;
  rclcpp::Time mission_start_time_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamicNavNode>());
  rclcpp::shutdown();
  return 0;
}
