#pragma once

#include <array>
#include <string>

#include <controller_interface/controller_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace serl_franka_controllers {

class JointPositionController : public controller_interface::ControllerInterface {
 public:
  [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  bool resolve_joint_state_indices();

  static constexpr int k_num_joints_ = 7;
  std::string robot_type_;
  std::string arm_prefix_;
  double motion_duration_{10.0};
  double elapsed_time_{0.0};

  std::array<size_t, k_num_joints_> position_state_indices_{};
  std::array<double, k_num_joints_> initial_pose_{};
  std::array<double, k_num_joints_> target_pose_{};
};

}  // namespace serl_franka_controllers
