#include <algorithm>
#include <array>
#include <string>

#include "pluginlib/class_list_macros.hpp"
#include "serl_franka_controllers/joint_position_controller.h"

namespace serl_franka_controllers {

controller_interface::InterfaceConfiguration
JointPositionController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= k_num_joints_; ++i) {
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/position");
  }
  return config;
}

controller_interface::InterfaceConfiguration
JointPositionController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= k_num_joints_; ++i) {
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/position");
  }
  return config;
}

controller_interface::return_type JointPositionController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& period) {
  elapsed_time_ += period.seconds();
  const double alpha = std::clamp(elapsed_time_ / motion_duration_, 0.0, 1.0);
  for (int i = 0; i < k_num_joints_; ++i) {
    const double command = (1.0 - alpha) * initial_pose_[i] + alpha * target_pose_[i];
    command_interfaces_[i].set_value(command);
  }
  return controller_interface::return_type::OK;
}

CallbackReturn JointPositionController::on_init() {
  auto_declare<std::string>("robot_type", "fr3");
  auto_declare<std::string>("arm_prefix", "");
  auto_declare<std::vector<double>>("target_joint_positions", {0.0, 0.0, 0.0, -1.9, 0.0, 2.0, 0.0});
  auto_declare<double>("motion_duration", motion_duration_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn JointPositionController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  robot_type_ = get_node()->get_parameter("robot_type").as_string();
  arm_prefix_ = get_node()->get_parameter("arm_prefix").as_string();
  arm_prefix_ = arm_prefix_.empty() ? "" : arm_prefix_ + "_";
  motion_duration_ = get_node()->get_parameter("motion_duration").as_double();
  const auto target_joint_positions =
      get_node()->get_parameter("target_joint_positions").as_double_array();
  if (target_joint_positions.size() != k_num_joints_) {
    RCLCPP_ERROR(get_node()->get_logger(),
                 "target_joint_positions must have %d values, got %zu", k_num_joints_,
                 target_joint_positions.size());
    return CallbackReturn::FAILURE;
  }
  for (int i = 0; i < k_num_joints_; ++i) {
    target_pose_[i] = target_joint_positions[i];
  }
  return CallbackReturn::SUCCESS;
}

CallbackReturn JointPositionController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!resolve_joint_state_indices()) {
    return CallbackReturn::ERROR;
  }
  for (int i = 0; i < k_num_joints_; ++i) {
    initial_pose_[i] = state_interfaces_[position_state_indices_[i]].get_value();
  }
  elapsed_time_ = 0.0;
  return CallbackReturn::SUCCESS;
}

bool JointPositionController::resolve_joint_state_indices() {
  for (int i = 0; i < k_num_joints_; ++i) {
    const std::string interface_name =
        arm_prefix_ + robot_type_ + "_joint" + std::to_string(i + 1) + "/position";
    const auto it =
        std::find_if(state_interfaces_.cbegin(), state_interfaces_.cend(), [&](const auto& state) {
          return state.get_name() == interface_name;
        });
    if (it == state_interfaces_.cend()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to find state interface %s",
                   interface_name.c_str());
      return false;
    }
    position_state_indices_[i] = static_cast<size_t>(std::distance(state_interfaces_.cbegin(), it));
  }
  return true;
}

}  // namespace serl_franka_controllers

PLUGINLIB_EXPORT_CLASS(serl_franka_controllers::JointPositionController,
                       controller_interface::ControllerInterface)
