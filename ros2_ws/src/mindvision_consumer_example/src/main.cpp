#include <memory>

#include "mindvision_consumer_example/consumer_node.hpp"
#include "rclcpp/rclcpp.hpp"

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<mindvision_consumer_example::RawBayerConsumerNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}

