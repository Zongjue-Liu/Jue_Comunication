#include "nhs_sentry_serial/nhs_sentry_serial_node.hpp"

#include "rclcpp/rclcpp.hpp"

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<nhs_sentry_serial::NhsSentrySerialNode>());
  rclcpp::shutdown();
  return 0;
}
