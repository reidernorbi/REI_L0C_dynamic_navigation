#include <chrono>
#include <cmath>
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/twist.hpp"

using namespace std::chrono_literals;

class ObstacleMoverNode : public rclcpp::Node
{
public:
  ObstacleMoverNode() : Node("obstacle_mover_node"), elapsed_sec_(0.0)
  {
    this->declare_parameter<double>("max_speed", 0.45);
    this->declare_parameter<double>("frequency_hz", 0.12);

    pub_obs1_ = this->create_publisher<geometry_msgs::msg::Twist>("/obstacle_1/cmd_vel", 10);
    pub_obs2_ = this->create_publisher<geometry_msgs::msg::Twist>("/obstacle_2/cmd_vel", 10);
    pub_obs3_ = this->create_publisher<geometry_msgs::msg::Twist>("/obstacle_3/cmd_vel", 10);

    timer_ = this->create_wall_timer(50ms, std::bind(&ObstacleMoverNode::timerCallback, this));
    RCLCPP_INFO(this->get_logger(), "ObstacleMoverNode elindult: 3 dinamikus akadaly mozgatasa aktiv.");
  }

private:
  void timerCallback()
  {
    const double max_speed = this->get_parameter("max_speed").as_double();
    const double freq = this->get_parameter("frequency_hz").as_double();
    const double omega = 2.0 * M_PI * freq;

    geometry_msgs::msg::Twist msg1, msg2, msg3;
    msg1.linear.y = max_speed * std::cos(omega * elapsed_sec_);
    msg2.linear.y = -max_speed * std::cos(omega * elapsed_sec_);
    msg3.linear.y = 0.8 * max_speed * std::sin(omega * elapsed_sec_);

    pub_obs1_->publish(msg1);
    pub_obs2_->publish(msg2);
    pub_obs3_->publish(msg3);

    elapsed_sec_ += 0.05;
  }

  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_obs1_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_obs2_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_obs3_;
  rclcpp::TimerBase::SharedPtr timer_;
  double elapsed_sec_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleMoverNode>());
  rclcpp::shutdown();
  return 0;
}
