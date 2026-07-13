#include <algorithm>
#include <cmath>
#include <exception>
#include <future>
#include <memory>
#include <string>
#include <vector>

#include <franka/robot_state.h>
#include <Eigen/SVD>
#include <franka_msgs/srv/set_full_collision_behavior.hpp>

#include "pluginlib/class_list_macros.hpp"
#include "serl_franka_controllers/cartesian_impedance_controller.h"

namespace serl_franka_controllers {

namespace {

franka_msgs::srv::SetFullCollisionBehavior::Request::SharedPtr
make_default_collision_behavior_request() {
  auto request = std::make_shared<franka_msgs::srv::SetFullCollisionBehavior::Request>();
  request->lower_torque_thresholds_nominal = {25.0, 25.0, 22.0, 20.0, 19.0, 17.0, 14.0};
  request->upper_torque_thresholds_nominal = {35.0, 35.0, 32.0, 30.0, 29.0, 27.0, 24.0};
  request->lower_torque_thresholds_acceleration = {25.0, 25.0, 22.0, 20.0, 19.0, 17.0, 14.0};
  request->upper_torque_thresholds_acceleration = {35.0, 35.0, 32.0, 30.0, 29.0, 27.0, 24.0};
  request->lower_force_thresholds_nominal = {30.0, 30.0, 30.0, 25.0, 25.0, 25.0};
  request->upper_force_thresholds_nominal = {40.0, 40.0, 40.0, 35.0, 35.0, 35.0};
  request->lower_force_thresholds_acceleration = {30.0, 30.0, 30.0, 25.0, 25.0, 25.0};
  request->upper_force_thresholds_acceleration = {40.0, 40.0, 40.0, 35.0, 35.0, 35.0};
  return request;
}

}  // namespace

controller_interface::InterfaceConfiguration
CartesianImpedanceController::command_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  for (int i = 1; i <= k_num_joints_; ++i) {
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/effort");
  }
  return config;
}

controller_interface::InterfaceConfiguration
CartesianImpedanceController::state_interface_configuration() const {
  controller_interface::InterfaceConfiguration config;
  config.type = controller_interface::interface_configuration_type::INDIVIDUAL;
  config.names = franka_cartesian_pose_->get_state_interface_names();
  for (int i = 1; i <= k_num_joints_; ++i) {
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/position");
  }
  for (int i = 1; i <= k_num_joints_; ++i) {
    config.names.push_back(arm_prefix_ + robot_type_ + "_joint" + std::to_string(i) + "/velocity");
  }
  for (const auto& name : franka_robot_model_->get_state_interface_names()) {
    config.names.push_back(name);
  }
  return config;
}

controller_interface::return_type CartesianImpedanceController::update(
    const rclcpp::Time& /*time*/,
    const rclcpp::Duration& /*period*/) {
  if (initialization_flag_) {
    std::tie(orientation_d_, position_d_) =
        franka_cartesian_pose_->getCurrentOrientationAndTranslation();
    {
      std::lock_guard<std::mutex> lock(target_pose_mutex_);
      orientation_d_target_ = orientation_d_;
      position_d_target_ = position_d_;
    }
    initialization_flag_ = false;
  }

  update_joint_states();

  const std::array<double, 42> jacobian_array =
      franka_robot_model_->getZeroJacobian(franka::Frame::kEndEffector);
  const std::array<double, 7> coriolis_array = franka_robot_model_->getCoriolisForceVector();

  if (publish_jacobian_.load()) {
    publish_jacobian(jacobian_array);
  }

  Matrix6x7d jacobian = Eigen::Map<const Matrix6x7d>(jacobian_array.data());
  Vector7d coriolis = Eigen::Map<const Vector7d>(coriolis_array.data());

  Eigen::Quaterniond orientation;
  Eigen::Vector3d position;
  std::tie(orientation, position) = franka_cartesian_pose_->getCurrentOrientationAndTranslation();
  const Eigen::Matrix3d rotation = orientation.toRotationMatrix();

  Vector6d error(Vector6d::Zero());
  error.head<3>() = position - position_d_;
  error.head<3>() =
      error.head<3>().cwiseMax(translational_clip_min_).cwiseMin(translational_clip_max_);

  if (orientation_d_.coeffs().dot(orientation.coeffs()) < 0.0) {
    orientation.coeffs() << -orientation.coeffs();
  }
  const Eigen::Quaterniond error_quaternion(orientation.inverse() * orientation_d_);
  error.tail<3>() << error_quaternion.x(), error_quaternion.y(), error_quaternion.z();
  error.tail<3>() = -rotation * error.tail<3>();
  error.tail<3>() = error.tail<3>().cwiseMax(rotational_clip_min_).cwiseMin(rotational_clip_max_);

  if (reset_error_integral_.exchange(false)) {
    error_integral_.setZero();
  }
  error_integral_.head<3>() =
      (error_integral_.head<3>() + error.head<3>()).cwiseMax(-0.1).cwiseMin(0.1);
  error_integral_.tail<3>() =
      (error_integral_.tail<3>() + error.tail<3>()).cwiseMax(-0.3).cwiseMin(0.3);

  const Vector7d tau_task =
      jacobian.transpose() * (-cartesian_stiffness_ * error -
                              cartesian_damping_ * (jacobian * dq_) - ki_ * error_integral_);

  const Matrix6x7d jacobian_transpose_pinv = pseudo_inverse(jacobian.transpose());
  Vector7d nullspace_position_error = q_d_nullspace_ - q_;
  Vector7d nullspace_velocity = dq_;
  nullspace_position_error(0) *= joint1_nullspace_stiffness_;
  nullspace_velocity(0) *= 2.0 * std::sqrt(joint1_nullspace_stiffness_);
  const Vector7d tau_nullspace =
      (Matrix7d::Identity() - jacobian.transpose() * jacobian_transpose_pinv) *
      (nullspace_stiffness_ * nullspace_position_error -
       (2.0 * std::sqrt(nullspace_stiffness_)) * nullspace_velocity);

  const Vector7d tau_d = saturate_torque_rate(tau_task + tau_nullspace + coriolis);
  for (int i = 0; i < k_num_joints_; ++i) {
    command_interfaces_[i].set_value(tau_d(i));
  }
  tau_d_last_ = tau_d;

  cartesian_stiffness_ =
      filter_params_ * cartesian_stiffness_target_ + (1.0 - filter_params_) * cartesian_stiffness_;
  cartesian_damping_ =
      filter_params_ * cartesian_damping_target_ + (1.0 - filter_params_) * cartesian_damping_;
  nullspace_stiffness_ =
      filter_params_ * nullspace_stiffness_target_ + (1.0 - filter_params_) * nullspace_stiffness_;
  joint1_nullspace_stiffness_ = filter_params_ * joint1_nullspace_stiffness_target_ +
                                (1.0 - filter_params_) * joint1_nullspace_stiffness_;
  ki_ = filter_params_ * ki_target_ + (1.0 - filter_params_) * ki_;

  std::lock_guard<std::mutex> lock(target_pose_mutex_);
  position_d_ = filter_params_ * position_d_target_ + (1.0 - filter_params_) * position_d_;
  orientation_d_ = orientation_d_.slerp(filter_params_, orientation_d_target_);

  return controller_interface::return_type::OK;
}

CallbackReturn CartesianImpedanceController::on_init() {
  try {
    auto_declare<std::string>("robot_type", "fr3");
    auto_declare<std::string>("arm_prefix", "");
    auto_declare<std::string>("equilibrium_pose_topic", "~/equilibrium_pose");
    auto_declare<double>("translational_stiffness", translational_stiffness_);
    auto_declare<double>("rotational_stiffness", rotational_stiffness_);
    auto_declare<double>("nullspace_stiffness", nullspace_stiffness_parameter_);
    auto_declare<double>("filter_params", filter_params_);
    auto_declare<double>("delta_tau_max", delta_tau_max_);
    auto_declare<double>("max_delta_translation", max_delta_translation_);
    auto_declare<double>("max_delta_rotation", max_delta_rotation_);

    auto_declare<double>("translational_damping", translational_damping_parameter_);
    auto_declare<double>("rotational_damping", rotational_damping_parameter_);
    auto_declare<double>("translational_Ki", translational_ki_parameter_);
    auto_declare<double>("rotational_Ki", rotational_ki_parameter_);
    auto_declare<double>("joint1_nullspace_stiffness", joint1_nullspace_stiffness_parameter_);
    auto_declare<bool>("publish_jacobian", publish_jacobian_.load());
    auto_declare<std::string>("jacobian_topic", jacobian_topic_);
    auto_declare<double>("translational_clip_neg_x", 0.01);
    auto_declare<double>("translational_clip_neg_y", 0.01);
    auto_declare<double>("translational_clip_neg_z", 0.01);
    auto_declare<double>("translational_clip_x", 0.01);
    auto_declare<double>("translational_clip_y", 0.01);
    auto_declare<double>("translational_clip_z", 0.01);
    auto_declare<double>("rotational_clip_neg_x", 0.05);
    auto_declare<double>("rotational_clip_neg_y", 0.05);
    auto_declare<double>("rotational_clip_neg_z", 0.05);
    auto_declare<double>("rotational_clip_x", 0.05);
    auto_declare<double>("rotational_clip_y", 0.05);
    auto_declare<double>("rotational_clip_z", 0.05);
  } catch (const std::exception& e) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to initialize parameters: %s", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

bool CartesianImpedanceController::assign_parameters() {
  robot_type_ = get_node()->get_parameter("robot_type").as_string();
  arm_prefix_ = get_node()->get_parameter("arm_prefix").as_string();
  arm_prefix_ = arm_prefix_.empty() ? "" : arm_prefix_ + "_";
  equilibrium_pose_topic_ = get_node()->get_parameter("equilibrium_pose_topic").as_string();
  translational_stiffness_ = get_node()->get_parameter("translational_stiffness").as_double();
  rotational_stiffness_ = get_node()->get_parameter("rotational_stiffness").as_double();
  nullspace_stiffness_parameter_ = get_node()->get_parameter("nullspace_stiffness").as_double();
  filter_params_ = get_node()->get_parameter("filter_params").as_double();
  delta_tau_max_ = get_node()->get_parameter("delta_tau_max").as_double();
  max_delta_translation_ = get_node()->get_parameter("max_delta_translation").as_double();
  max_delta_rotation_ = get_node()->get_parameter("max_delta_rotation").as_double();

  translational_damping_parameter_ = get_node()->get_parameter("translational_damping").as_double();
  rotational_damping_parameter_ = get_node()->get_parameter("rotational_damping").as_double();
  translational_ki_parameter_ = get_node()->get_parameter("translational_Ki").as_double();
  rotational_ki_parameter_ = get_node()->get_parameter("rotational_Ki").as_double();
  joint1_nullspace_stiffness_parameter_ =
      get_node()->get_parameter("joint1_nullspace_stiffness").as_double();
  publish_jacobian_.store(get_node()->get_parameter("publish_jacobian").as_bool());
  jacobian_topic_ = get_node()->get_parameter("jacobian_topic").as_string();

  translational_clip_min_ << -get_node()->get_parameter("translational_clip_neg_x").as_double(),
      -get_node()->get_parameter("translational_clip_neg_y").as_double(),
      -get_node()->get_parameter("translational_clip_neg_z").as_double();
  translational_clip_max_ << get_node()->get_parameter("translational_clip_x").as_double(),
      get_node()->get_parameter("translational_clip_y").as_double(),
      get_node()->get_parameter("translational_clip_z").as_double();
  rotational_clip_min_ << -get_node()->get_parameter("rotational_clip_neg_x").as_double(),
      -get_node()->get_parameter("rotational_clip_neg_y").as_double(),
      -get_node()->get_parameter("rotational_clip_neg_z").as_double();
  rotational_clip_max_ << get_node()->get_parameter("rotational_clip_x").as_double(),
      get_node()->get_parameter("rotational_clip_y").as_double(),
      get_node()->get_parameter("rotational_clip_z").as_double();

  if (translational_stiffness_ <= 0.0 || rotational_stiffness_ <= 0.0 ||
      nullspace_stiffness_parameter_ <= 0.0 || filter_params_ <= 0.0 || filter_params_ > 1.0 ||
      delta_tau_max_ <= 0.0 || max_delta_translation_ <= 0.0 || max_delta_rotation_ <= 0.0 ||
      translational_damping_parameter_ < 0.0 || rotational_damping_parameter_ < 0.0 ||
      translational_ki_parameter_ < 0.0 || rotational_ki_parameter_ < 0.0 ||
      joint1_nullspace_stiffness_parameter_ <= 0.0 ||
      (translational_clip_min_.array() >= 0.0).any() ||
      (translational_clip_max_.array() <= 0.0).any() ||
      (rotational_clip_min_.array() >= 0.0).any() || (rotational_clip_max_.array() <= 0.0).any() ||
      jacobian_topic_.empty()) {
    RCLCPP_ERROR(get_node()->get_logger(), "Invalid impedance controller parameters.");
    return false;
  }

  update_stiffness_targets(translational_stiffness_, rotational_stiffness_,
                           nullspace_stiffness_parameter_);
  cartesian_damping_target_.topLeftCorner<3, 3>() =
      translational_damping_parameter_ * Eigen::Matrix3d::Identity();
  cartesian_damping_target_.bottomRightCorner<3, 3>() =
      rotational_damping_parameter_ * Eigen::Matrix3d::Identity();
  ki_target_.topLeftCorner<3, 3>() = translational_ki_parameter_ * Eigen::Matrix3d::Identity();
  ki_target_.bottomRightCorner<3, 3>() = rotational_ki_parameter_ * Eigen::Matrix3d::Identity();
  joint1_nullspace_stiffness_target_ = joint1_nullspace_stiffness_parameter_;
  cartesian_stiffness_ = cartesian_stiffness_target_;
  cartesian_damping_ = cartesian_damping_target_;
  ki_ = ki_target_;
  nullspace_stiffness_ = nullspace_stiffness_target_;
  joint1_nullspace_stiffness_ = joint1_nullspace_stiffness_target_;
  return true;
}

CallbackReturn CartesianImpedanceController::on_configure(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  if (!assign_parameters()) {
    return CallbackReturn::FAILURE;
  }

  franka_cartesian_pose_ =
      std::make_unique<franka_semantic_components::FrankaCartesianPoseInterface>(
          franka_semantic_components::FrankaCartesianPoseInterface(arm_prefix_, false));
  franka_robot_model_ = std::make_unique<franka_semantic_components::FrankaRobotModel>(
      franka_semantic_components::FrankaRobotModel(
          arm_prefix_ + robot_type_ + "/" + k_robot_model_interface_name_,
          arm_prefix_ + robot_type_ + "/" + k_robot_state_interface_name_));

  auto collision_client = get_node()->create_client<franka_msgs::srv::SetFullCollisionBehavior>(
      "service_server/set_full_collision_behavior");
  if (!collision_client->wait_for_service(std::chrono::seconds(5))) {
    RCLCPP_ERROR(get_node()->get_logger(), "Collision behavior service is not available.");
    return CallbackReturn::ERROR;
  }

  auto future_result =
      collision_client->async_send_request(make_default_collision_behavior_request());
  if (future_result.wait_for(std::chrono::seconds(5)) != std::future_status::ready) {
    RCLCPP_ERROR(get_node()->get_logger(), "Timed out setting collision behavior.");
    return CallbackReturn::ERROR;
  }
  if (!future_result.get()->success) {
    RCLCPP_ERROR(get_node()->get_logger(), "Failed to set default collision behavior.");
    return CallbackReturn::ERROR;
  }

  equilibrium_pose_subscriber_ = get_node()->create_subscription<geometry_msgs::msg::PoseStamped>(
      equilibrium_pose_topic_, rclcpp::SystemDefaultsQoS(),
      std::bind(&CartesianImpedanceController::equilibrium_pose_callback, this,
                std::placeholders::_1));
  parameters_callback_handle_ = get_node()->add_on_set_parameters_callback(
      std::bind(&CartesianImpedanceController::parameters_callback, this, std::placeholders::_1));

  jacobian_publisher_ =
      get_node()->create_publisher<std_msgs::msg::Float64MultiArray>(jacobian_topic_, 1);
  realtime_jacobian_publisher_ =
      std::make_shared<realtime_tools::RealtimePublisher<std_msgs::msg::Float64MultiArray>>(
          jacobian_publisher_);
  realtime_jacobian_publisher_->msg_.data.resize(42);

  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianImpedanceController::on_activate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  franka_cartesian_pose_->assign_loaned_state_interfaces(state_interfaces_);
  franka_robot_model_->assign_loaned_state_interfaces(state_interfaces_);

  if (!resolve_joint_state_indices()) {
    return CallbackReturn::ERROR;
  }

  update_joint_states();
  q_d_nullspace_ = q_;
  tau_d_last_.setZero();
  error_integral_.setZero();
  initialization_flag_ = true;
  return CallbackReturn::SUCCESS;
}

CallbackReturn CartesianImpedanceController::on_deactivate(
    const rclcpp_lifecycle::State& /*previous_state*/) {
  franka_cartesian_pose_->release_interfaces();
  franka_robot_model_->release_interfaces();
  return CallbackReturn::SUCCESS;
}

bool CartesianImpedanceController::resolve_joint_state_indices() {
  for (int i = 0; i < k_num_joints_; ++i) {
    const std::string position_name =
        arm_prefix_ + robot_type_ + "_joint" + std::to_string(i + 1) + "/position";
    const std::string velocity_name =
        arm_prefix_ + robot_type_ + "_joint" + std::to_string(i + 1) + "/velocity";

    const auto position_it =
        std::find_if(state_interfaces_.cbegin(), state_interfaces_.cend(),
                     [&](const auto& state) { return state.get_name() == position_name; });
    const auto velocity_it =
        std::find_if(state_interfaces_.cbegin(), state_interfaces_.cend(),
                     [&](const auto& state) { return state.get_name() == velocity_name; });

    if (position_it == state_interfaces_.cend() || velocity_it == state_interfaces_.cend()) {
      RCLCPP_ERROR(get_node()->get_logger(), "Failed to resolve joint state interfaces.");
      return false;
    }

    position_state_indices_[i] =
        static_cast<size_t>(std::distance(state_interfaces_.cbegin(), position_it));
    velocity_state_indices_[i] =
        static_cast<size_t>(std::distance(state_interfaces_.cbegin(), velocity_it));
  }
  return true;
}

void CartesianImpedanceController::update_joint_states() {
  for (int i = 0; i < k_num_joints_; ++i) {
    q_(i) = state_interfaces_[position_state_indices_[i]].get_value();
    dq_(i) = state_interfaces_[velocity_state_indices_[i]].get_value();
  }
}

void CartesianImpedanceController::publish_jacobian(const std::array<double, 42>& jacobian) {
  if (realtime_jacobian_publisher_ && realtime_jacobian_publisher_->trylock()) {
    std::copy(jacobian.begin(), jacobian.end(), realtime_jacobian_publisher_->msg_.data.begin());
    realtime_jacobian_publisher_->unlockAndPublish();
  }
}

void CartesianImpedanceController::update_stiffness_targets(double translational_stiffness,
                                                            double rotational_stiffness,
                                                            double nullspace_stiffness) {
  cartesian_stiffness_target_.setZero();
  cartesian_stiffness_target_.topLeftCorner<3, 3>() =
      translational_stiffness * Eigen::Matrix3d::Identity();
  cartesian_stiffness_target_.bottomRightCorner<3, 3>() =
      rotational_stiffness * Eigen::Matrix3d::Identity();

  cartesian_damping_target_.setZero();
  cartesian_damping_target_.topLeftCorner<3, 3>() =
      2.0 * std::sqrt(translational_stiffness) * Eigen::Matrix3d::Identity();
  cartesian_damping_target_.bottomRightCorner<3, 3>() =
      2.0 * std::sqrt(rotational_stiffness) * Eigen::Matrix3d::Identity();

  nullspace_stiffness_target_ = nullspace_stiffness;
}

void CartesianImpedanceController::equilibrium_pose_callback(
    const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
  std::lock_guard<std::mutex> lock(target_pose_mutex_);
  reset_error_integral_.store(true);
  Eigen::Vector3d requested_position;
  requested_position << msg->pose.position.x, msg->pose.position.y, msg->pose.position.z;
  Eigen::Vector3d position_delta = requested_position - position_d_target_;
  const double position_delta_norm = position_delta.norm();
  if (position_delta_norm > max_delta_translation_) {
    position_delta *= max_delta_translation_ / position_delta_norm;
  }
  position_d_target_ += position_delta;

  Eigen::Quaterniond orientation_target(msg->pose.orientation.w, msg->pose.orientation.x,
                                        msg->pose.orientation.y, msg->pose.orientation.z);
  if (orientation_target.norm() < 1e-6) {
    RCLCPP_WARN(get_node()->get_logger(), "Ignoring invalid equilibrium pose quaternion.");
    return;
  }
  orientation_target.normalize();

  if (orientation_d_target_.coeffs().dot(orientation_target.coeffs()) < 0.0) {
    orientation_target.coeffs() << -orientation_target.coeffs();
  }

  const Eigen::Quaterniond delta_quaternion = orientation_d_target_.inverse() * orientation_target;
  const Eigen::AngleAxisd delta_angle_axis(delta_quaternion);
  if (std::abs(delta_angle_axis.angle()) > max_delta_rotation_) {
    const double interpolation = max_delta_rotation_ / std::abs(delta_angle_axis.angle());
    orientation_d_target_ = orientation_d_target_.slerp(interpolation, orientation_target);
  } else {
    orientation_d_target_ = orientation_target;
  }
}

CartesianImpedanceController::Matrix6x7d CartesianImpedanceController::pseudo_inverse(
    const Matrix7x6d& matrix) const {
  constexpr double kTolerance = 1e-6;
  const Eigen::JacobiSVD<Eigen::MatrixXd> svd(matrix, Eigen::ComputeThinU | Eigen::ComputeThinV);
  Eigen::MatrixXd singular_values_inverse = Eigen::MatrixXd::Zero(6, 6);
  for (int i = 0; i < svd.singularValues().size(); ++i) {
    if (svd.singularValues()(i) > kTolerance) {
      singular_values_inverse(i, i) = 1.0 / svd.singularValues()(i);
    }
  }
  return (svd.matrixV() * singular_values_inverse * svd.matrixU().transpose())
      .template cast<double>();
}

CartesianImpedanceController::Vector7d CartesianImpedanceController::saturate_torque_rate(
    const Vector7d& tau_d_calculated) const {
  Vector7d tau_d_saturated = Vector7d::Zero();
  for (int i = 0; i < k_num_joints_; ++i) {
    const double difference = tau_d_calculated(i) - tau_d_last_(i);
    tau_d_saturated(i) = tau_d_last_(i) + std::clamp(difference, -delta_tau_max_, delta_tau_max_);
  }
  return tau_d_saturated;
}

rcl_interfaces::msg::SetParametersResult CartesianImpedanceController::parameters_callback(
    const std::vector<rclcpp::Parameter>& parameters) {
  double translational_stiffness = translational_stiffness_;
  double rotational_stiffness = rotational_stiffness_;
  double nullspace_stiffness = nullspace_stiffness_parameter_;
  double joint1_nullspace_stiffness = joint1_nullspace_stiffness_parameter_;
  double translational_damping = translational_damping_parameter_;
  double rotational_damping = rotational_damping_parameter_;
  double translational_ki = translational_ki_parameter_;
  double rotational_ki = rotational_ki_parameter_;
  double filter_params = filter_params_;
  double delta_tau_max = delta_tau_max_;
  double max_delta_translation = max_delta_translation_;
  double max_delta_rotation = max_delta_rotation_;
  Eigen::Vector3d translational_clip_min = translational_clip_min_;
  Eigen::Vector3d translational_clip_max = translational_clip_max_;
  Eigen::Vector3d rotational_clip_min = rotational_clip_min_;
  Eigen::Vector3d rotational_clip_max = rotational_clip_max_;
  bool publish_jacobian = publish_jacobian_.load();

  for (const auto& parameter : parameters) {
    const auto& name = parameter.get_name();
    if (name == "translational_stiffness") {
      translational_stiffness = parameter.as_double();
    } else if (name == "rotational_stiffness") {
      rotational_stiffness = parameter.as_double();
    } else if (name == "nullspace_stiffness") {
      nullspace_stiffness = parameter.as_double();
    } else if (name == "filter_params") {
      filter_params = parameter.as_double();
    } else if (name == "delta_tau_max") {
      delta_tau_max = parameter.as_double();
    } else if (name == "max_delta_translation") {
      max_delta_translation = parameter.as_double();
    } else if (name == "max_delta_rotation") {
      max_delta_rotation = parameter.as_double();
    } else if (name == "translational_damping") {
      translational_damping = parameter.as_double();
    } else if (name == "rotational_damping") {
      rotational_damping = parameter.as_double();
    } else if (name == "translational_Ki") {
      translational_ki = parameter.as_double();
    } else if (name == "rotational_Ki") {
      rotational_ki = parameter.as_double();
    } else if (name == "joint1_nullspace_stiffness") {
      joint1_nullspace_stiffness = parameter.as_double();
    } else if (name == "publish_jacobian") {
      publish_jacobian = parameter.as_bool();
    } else if (name == "robot_type" || name == "arm_prefix" || name == "equilibrium_pose_topic" ||
               name == "jacobian_topic") {
      const std::string current_value =
          name == "robot_type" ? robot_type_
          : name == "arm_prefix"
              ? (arm_prefix_.empty() ? "" : arm_prefix_.substr(0, arm_prefix_.size() - 1))
          : name == "equilibrium_pose_topic" ? equilibrium_pose_topic_
                                             : jacobian_topic_;
      if (parameter.as_string() != current_value) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = false;
        result.reason = name + " can only be changed while configuring the controller.";
        return result;
      }
    } else if (name == "translational_clip_neg_x") {
      translational_clip_min(0) = -parameter.as_double();
    } else if (name == "translational_clip_neg_y") {
      translational_clip_min(1) = -parameter.as_double();
    } else if (name == "translational_clip_neg_z") {
      translational_clip_min(2) = -parameter.as_double();
    } else if (name == "translational_clip_x") {
      translational_clip_max(0) = parameter.as_double();
    } else if (name == "translational_clip_y") {
      translational_clip_max(1) = parameter.as_double();
    } else if (name == "translational_clip_z") {
      translational_clip_max(2) = parameter.as_double();
    } else if (name == "rotational_clip_neg_x") {
      rotational_clip_min(0) = -parameter.as_double();
    } else if (name == "rotational_clip_neg_y") {
      rotational_clip_min(1) = -parameter.as_double();
    } else if (name == "rotational_clip_neg_z") {
      rotational_clip_min(2) = -parameter.as_double();
    } else if (name == "rotational_clip_x") {
      rotational_clip_max(0) = parameter.as_double();
    } else if (name == "rotational_clip_y") {
      rotational_clip_max(1) = parameter.as_double();
    } else if (name == "rotational_clip_z") {
      rotational_clip_max(2) = parameter.as_double();
    }
  }

  rcl_interfaces::msg::SetParametersResult result;
  if (translational_stiffness <= 0.0 || rotational_stiffness <= 0.0 || nullspace_stiffness <= 0.0 ||
      joint1_nullspace_stiffness <= 0.0 || translational_damping < 0.0 ||
      rotational_damping < 0.0 || translational_ki < 0.0 || rotational_ki < 0.0 ||
      filter_params <= 0.0 || filter_params > 1.0 || delta_tau_max <= 0.0 ||
      max_delta_translation <= 0.0 || max_delta_rotation <= 0.0 ||
      (translational_clip_min.array() >= 0.0).any() ||
      (translational_clip_max.array() <= 0.0).any() || (rotational_clip_min.array() >= 0.0).any() ||
      (rotational_clip_max.array() <= 0.0).any()) {
    result.successful = false;
    result.reason = "Invalid impedance parameter update.";
    return result;
  }

  translational_stiffness_ = translational_stiffness;
  rotational_stiffness_ = rotational_stiffness;
  nullspace_stiffness_parameter_ = nullspace_stiffness;
  joint1_nullspace_stiffness_parameter_ = joint1_nullspace_stiffness;
  translational_damping_parameter_ = translational_damping;
  rotational_damping_parameter_ = rotational_damping;
  translational_ki_parameter_ = translational_ki;
  rotational_ki_parameter_ = rotational_ki;
  filter_params_ = filter_params;
  delta_tau_max_ = delta_tau_max;
  max_delta_translation_ = max_delta_translation;
  max_delta_rotation_ = max_delta_rotation;
  translational_clip_min_ = translational_clip_min;
  translational_clip_max_ = translational_clip_max;
  rotational_clip_min_ = rotational_clip_min;
  rotational_clip_max_ = rotational_clip_max;
  publish_jacobian_.store(publish_jacobian);
  update_stiffness_targets(translational_stiffness_, rotational_stiffness_,
                           nullspace_stiffness_parameter_);
  cartesian_damping_target_.topLeftCorner<3, 3>() =
      translational_damping_parameter_ * Eigen::Matrix3d::Identity();
  cartesian_damping_target_.bottomRightCorner<3, 3>() =
      rotational_damping_parameter_ * Eigen::Matrix3d::Identity();
  ki_target_.topLeftCorner<3, 3>() = translational_ki_parameter_ * Eigen::Matrix3d::Identity();
  ki_target_.bottomRightCorner<3, 3>() = rotational_ki_parameter_ * Eigen::Matrix3d::Identity();
  joint1_nullspace_stiffness_target_ = joint1_nullspace_stiffness_parameter_;

  result.successful = true;
  return result;
}

}  // namespace serl_franka_controllers

PLUGINLIB_EXPORT_CLASS(serl_franka_controllers::CartesianImpedanceController,
                       controller_interface::ControllerInterface)
