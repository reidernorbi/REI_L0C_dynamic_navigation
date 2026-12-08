#include <memory>
#include "rclcpp/rclcpp.hpp"

class DynamicNavNode : public rclcpp::Node
{
public:
  DynamicNavNode() : Node("dynamic_nav_node")
  {
    RCLCPP_INFO(this->get_logger(), "Dynamic Navigation Node elindult.");
  }
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<DynamicNavNode>());
  rclcpp::shutdown();
  return 0;
}
