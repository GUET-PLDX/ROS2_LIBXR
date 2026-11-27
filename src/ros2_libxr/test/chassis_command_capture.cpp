#include "message.hpp"
#include "ros2_libxr/navigation_link.hpp"

#include <memory>
#include <std_msgs/msg/u_int8_multi_array.hpp>

// Replay-only executable: inject the transport before constructing the bridge,
// so no USB discovery, serial port, or hardware thread is ever created.
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto capture = std::make_shared<rclcpp::Node>("chassis_command_capture");
  auto publisher =
    capture->create_publisher<std_msgs::msg::UInt8MultiArray>("/chassis/test/nav_packet", 10);
  auto bridge = ros2_libxr::createNavigationLink([publisher](const auto & command, const auto &) {
    std_msgs::msg::UInt8MultiArray message;
    message.data.resize(LibXR::Topic::PACK_BASE_SIZE + sizeof(command));
    LibXR::Topic::PackData(LibXR::CRC32::Calculate("nav_data", 8),
      {message.data.data(), message.data.size()},
      LibXR::MicrosecondTimestamp(123),
      {&command, sizeof(command)});
    publisher->publish(message);
  });
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(capture);
  executor.add_node(bridge);
  executor.spin();
  rclcpp::shutdown();
}
