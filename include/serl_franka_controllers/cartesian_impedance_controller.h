// Adapted for ROS 2 and the current franka_ros2 interfaces.

#pragma once

#include <array>
#include <atomic>
#include <mutex>
#include <string>

#include <Eigen/Dense>
#include <controller_interface/controller_interface.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>

#include "franka_semantic_components/franka_cartesian_pose_interface.hpp"
#include "franka_semantic_components/franka_robot_model.hpp"

using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;

namespace serl_franka_controllers {

class CartesianImpedanceController : public controller_interface::ControllerInterface {
 public:
  using Vector7d = Eigen::Matrix<double, 7, 1>;
  using Vector6d = Eigen::Matrix<double, 6, 1>;
  using Matrix6d = Eigen::Matrix<double, 6, 6>;
  using Matrix7d = Eigen::Matrix<double, 7, 7>;
  using Matrix6x7d = Eigen::Matrix<double, 6, 7>;
  using Matrix7x6d = Eigen::Matrix<double, 7, 6>;

  [[nodiscard]] controller_interface::InterfaceConfiguration command_interface_configuration()
      const override;
  [[nodiscard]] controller_interface::InterfaceConfiguration state_interface_configuration()
      const override;
  controller_interface::return_type update(const rclcpp::Time& time,
                                           const rclcpp::Duration& period) override;
  CallbackReturn on_init() override;
  CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;
  CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

 private:
  bool assign_parameters();
  bool resolve_joint_state_indices();
  void update_joint_states();
  void update_stiffness_targets(double translational_stiffness,
                                double rotational_stiffness,
                                double nullspace_stiffness);
  void publish_jacobian(const std::array<double, 42>& jacobian);
  void equilibrium_pose_callback(const geometry_msgs::msg::PoseStamped::SharedPtr msg);
  Matrix6x7d pseudo_inverse(const Matrix7x6d& matrix) const;
  Vector7d saturate_torque_rate(const Vector7d& tau_d_calculated) const;
  rcl_interfaces::msg::SetParametersResult parameters_callback(
      const std::vector<rclcpp::Parameter>& parameters);

  std::unique_ptr<franka_semantic_components::FrankaCartesianPoseInterface> franka_cartesian_pose_;
  std::unique_ptr<franka_semantic_components::FrankaRobotModel> franka_robot_model_;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr equilibrium_pose_subscriber_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr jacobian_publisher_;
  std::shared_ptr<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>
      realtime_jacobian_publisher_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameters_callback_handle_;

  std::string robot_type_;
  std::string arm_prefix_;
  std::string equilibrium_pose_topic_;

  const std::string k_robot_state_interface_name_{"robot_state"};
  const std::string k_robot_model_interface_name_{"robot_model"};
  static constexpr int k_num_joints_ = 7;

  std::array<size_t, k_num_joints_> position_state_indices_{};
  std::array<size_t, k_num_joints_> velocity_state_indices_{};

  Vector7d q_{Vector7d::Zero()};
  Vector7d dq_{Vector7d::Zero()};
  Vector7d q_d_nullspace_{Vector7d::Zero()};
  Vector7d tau_d_last_{Vector7d::Zero()};

  Matrix6d cartesian_stiffness_{Matrix6d::Zero()};
  Matrix6d cartesian_stiffness_target_{Matrix6d::Zero()};
  Matrix6d cartesian_damping_{Matrix6d::Zero()};
  Matrix6d cartesian_damping_target_{Matrix6d::Zero()};
  Matrix6d ki_{Matrix6d::Zero()};
  Matrix6d ki_target_{Matrix6d::Zero()};
  Vector6d error_integral_{Vector6d::Zero()};
  std::atomic_bool reset_error_integral_{false};
  Eigen::Vector3d translational_clip_min_{Eigen::Vector3d::Constant(-0.01)};
  Eigen::Vector3d translational_clip_max_{Eigen::Vector3d::Constant(0.01)};
  Eigen::Vector3d rotational_clip_min_{Eigen::Vector3d::Constant(-0.05)};
  Eigen::Vector3d rotational_clip_max_{Eigen::Vector3d::Constant(0.05)};
  double nullspace_stiffness_{10.0};
  double nullspace_stiffness_target_{10.0};
  double joint1_nullspace_stiffness_{10.0};
  double joint1_nullspace_stiffness_target_{10.0};

  Eigen::Vector3d position_d_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation_d_{Eigen::Quaterniond::Identity()};
  Eigen::Vector3d position_d_target_{Eigen::Vector3d::Zero()};
  Eigen::Quaterniond orientation_d_target_{Eigen::Quaterniond::Identity()};

  std::mutex target_pose_mutex_;

  double translational_stiffness_{120.0};
  double rotational_stiffness_{8.0};
  double nullspace_stiffness_parameter_{10.0};
  double filter_params_{0.002};
  double delta_tau_max_{0.5};
  double max_delta_translation_{0.01};
  double max_delta_rotation_{0.25};
  bool initialization_flag_{true};

  // Declared for compatibility with PLD_JD / legacy SERL parameter updates.
  double translational_damping_parameter_{22.0};
  double rotational_damping_parameter_{5.7};
  double translational_ki_parameter_{0.0};
  double rotational_ki_parameter_{0.0};
  double joint1_nullspace_stiffness_parameter_{10.0};
  std::atomic_bool publish_jacobian_{false};
  std::string jacobian_topic_{"~/franka_jacobian"};
};

}  // namespace serl_franka_controllers
