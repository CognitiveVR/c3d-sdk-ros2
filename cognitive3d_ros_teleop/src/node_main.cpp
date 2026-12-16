// `ros2 run cognitive3d_ros_teleop teleop_node` -- the teleop node's entry point.
//
// A node its configuration cannot run with says which parameter or variable and exits 2, rather
// than dying with an exception's type name.
#include <rclcpp/rclcpp.hpp>

#include <cstdio>
#include <exception>
#include <memory>

#include "cognitive3d_ros_teleop/teleop_node.hpp"

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  std::shared_ptr<cognitive3d_ros_teleop::TeleopNode> node;
  try {
    node = std::make_shared<cognitive3d_ros_teleop::TeleopNode>(rclcpp::NodeOptions());
  } catch (const std::exception& e) {
    std::fprintf(stderr, "cognitive3d_teleop: %s\n", e.what());
    rclcpp::shutdown();
    return 2;
  }
  rclcpp::spin(node);
  node.reset();
  rclcpp::shutdown();
  return 0;
}
