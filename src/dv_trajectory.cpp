// Trzyma zapisane trajektorie testowe i wysyła wybraną (raz, transient_local) na dv/trajectory.
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "putm_controller/dv_core.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("dv_trajectory");
  const auto name = node->declare_parameter<std::string>("trajectory", "straight10");
  const double v_max = node->declare_parameter<double>("v_max", 4.0);
  const double max_torque = node->declare_parameter<double>("max_torque", putm::dv::TAU_MAX);
  if (!(v_max > 0 && max_torque > 0)) throw std::runtime_error("v_max i max_torque muszą być > 0");

  auto path = putm::dv::Path::load_csv(
      ament_index_cpp::get_package_share_directory("putm_controller") + "/trajectories/" + name + ".csv");
  path.limit(v_max, max_torque);

  auto publisher = node->create_publisher<std_msgs::msg::Float64MultiArray>(
      "dv/trajectory", rclcpp::QoS(1).reliable().transient_local());
  std_msgs::msg::Float64MultiArray msg;
  msg.data = path.pack();
  publisher->publish(msg);
  RCLCPP_INFO(node->get_logger(), "Trajektoria %s: %.1f m, v_max %.1f m/s", name.c_str(), path.path_len, v_max);
  rclcpp::spin(node);
  rclcpp::shutdown();
}
