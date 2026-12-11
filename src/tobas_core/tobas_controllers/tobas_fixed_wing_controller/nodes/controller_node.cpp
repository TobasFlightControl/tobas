// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <ranges>

#include <tobas_constants/ros.hpp>
#include <tobas_constants/time.hpp>
#include <tobas_control/lqd.hpp>
#include <tobas_kdl/tree_mass_holder.hpp>
#include <tobas_node/node.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_ros2_tools/time.hpp>
#include <tobas_std_tools/standard_atmosphere.hpp>
#include <tobas_std_tools/universal_constants.hpp>
#include <tobas_tools/command_priority_handler.hpp>
#include <tobas_tools/coordinates.hpp>
#include <tobas_tools/fixed_wing.hpp>

#include <tobas_command_msgs/msg/speed_roll_delta_pitch.hpp>
#include <tobas_drone_msgs_adapter/drone.hpp>
#include <tobas_kdl_msgs_adapter/tree.hpp>
#include <tobas_msgs/msg/arming.hpp>
#include <tobas_msgs/msg/fluid_pressure.hpp>
#include <tobas_msgs/msg/joint_command_array.hpp>
#include <tobas_msgs/msg/rotor_thrust_array.hpp>
#include <tobas_msgs_adapter/odometry_with_covariance_stamped.hpp>

#include "tobas_fixed_wing_controller/fw_micro_disturbance_eom.hpp"

namespace tobas::fixed_wing
{
class ControllerNode : public BaseNode
{
  using self = ControllerNode;
  using super = BaseNode;

public:
  explicit ControllerNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  struct DynamicParameters
  {
    long forward_speed_weight;
    long alpha_weight;
    long beta_weight;
    long attitude_weight;
    long angular_velocity_weight;
    long thrust_weight_log10;
    long thrust_rate_weight_log10;
    long deflection_weight_log10;
    long deflection_rate_weight_log10;
  } params_;

  Drone drone_;
  kdl::Tree tree_;
  bool drone_received_ = false;
  bool tree_received_ = false;

  kdl::TreeMassHolder mass_holder_;
  MicroDisturbanceEoM eom_;

  // Fixed values
  kdl::JntArray q_0_;

  bool is_initialized_ = false;
  bool topics_received_ = false;
  CommandPriorityHandler cmd_priority_handler_;
  tobas_msgs::msg::FluidPressure::ConstSharedPtr air_pressure_;         ///< Atmospheric pressure
  tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr odom_flu_;  ///< Current state in the FLU coordinate system
  /** Current command in the FLU coordinate system */
  tobas_command_msgs::msg::SpeedRollDeltaPitch::ConstSharedPtr cmd_flu_;
  tobas_msgs::Odometry odom_frd_;                         ///< Current state in the FRD coordinate system
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;        ///< Rotor arming state
  tobas_command_msgs::msg::SpeedRollDeltaPitch cmd_frd_;  ///< Current command in the FRD coordinate system
  ctrl::LQD lqd_;                                         ///< Optimal regulator

  // Publishers
  ros2::PublisherPtr<tobas_msgs::msg::RotorThrustArray> tar_thrusts_pub_;
  ros2::PublisherPtr<tobas_msgs::msg::JointCommandArray> tar_angles_pub_;

  // Subscribers
  ros2::SubscriberPtr<Drone> drone_sub_;
  ros2::SubscriberPtr<kdl::Tree> tree_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::FluidPressure> air_pressure_sub_;
  ros2::SubscriberPtr<tobas_msgs::OdometryWithCovarianceStamped> odom_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Arming> arming_sub_;
  ros2::SubscriberPtr<tobas_command_msgs::msg::SpeedRollDeltaPitch> cmd_sub_;

  // Timers
  ros2::TimerPtr check_topics_timer_;

  void initialize();
  void updateCurrentStateVector();
  void updateSetStateVector();
  void publishThrusts(const builtin_interfaces::msg::Time& _stamp, const Eigen::VectorXd& _thrusts);
  void publishDeflections(const builtin_interfaces::msg::Time& _stamp, const Eigen::VectorXd& _deflections);
  bool isCommandAccepted(const tobas_command_msgs::msg::Priority& _priority);

  void updateForwardSpeedWeight();
  void updateAlphaWeight();
  void updateBetaWeight();
  void updateAttitudeWeight();
  void updateAngularVelicityWeight();
  void updateThrustWeightLog10();
  void updateThrustRateWeightLog10();
  void updateDeflectionWeightLog10();
  void updateDeflectionRateWeightLog10();
  void updateParameters();

  void forwardSpeedWeightCb(long _p);
  void alphaWeightCb(long _p);
  void betaWeightCb(long _p);
  void attitudeWeightCb(long _p);
  void angularVelicityWeightCb(long _p);
  void thrustWeightLog10Cb(long _p);
  void thrustRateWeightLog10Cb(long _p);
  void deflectionWeightLog10Cb(long _p);
  void deflectionRateWeightLog10Cb(long _p);

  void droneCb(const Drone::ConstSharedPtr& _drone);
  void treeCb(const kdl::Tree::ConstSharedPtr& _tree);
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
  void airPressureCb(const tobas_msgs::msg::FluidPressure::ConstSharedPtr& _pressure);
  void odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom_flu);
  void commandCb(const tobas_command_msgs::msg::SpeedRollDeltaPitch::ConstSharedPtr& _cmd_flu);

  void checkTopicsTimerCb();
};

ControllerNode::ControllerNode(const rclcpp::NodeOptions& _options)
  : super(node::kController, nodeOptions_DParam(_options)), mass_holder_(tree_), eom_(drone_, tree_)
{
  // Register dynamic parameters.
  addDynamicIntParam("forward_speed_weight", &self::forwardSpeedWeightCb, this, 5, 1, 1, 20);
  addDynamicIntParam("alpha_weight", &self::alphaWeightCb, this, 5, 1, 1, 20);
  addDynamicIntParam("beta_weight", &self::betaWeightCb, this, 5, 1, 1, 20);
  addDynamicIntParam("attitude_weight", &self::attitudeWeightCb, this, 5, 1, 1, 20);
  addDynamicIntParam("angular_velocity_weight", &self::angularVelicityWeightCb, this, 5, 1, 1, 20);
  addDynamicIntParam("thrust_weight_log10", &self::thrustWeightLog10Cb, this, 1, -3, -3, 3);
  addDynamicIntParam("thrust_rate_weight_log10", &self::thrustRateWeightLog10Cb, this, 1, -1, -3, 3);
  addDynamicIntParam("deflection_weight_log10", &self::deflectionWeightLog10Cb, this, 1, -3, -3, 3);
  addDynamicIntParam("deflection_rate_weight_log10", &self::deflectionRateWeightLog10Cb, this, 1, -1, -3, 3);

  // Register publishers.
  tar_thrusts_pub_ = createPublisher<tobas_msgs::msg::RotorThrustArray>(topic::kRotorThrustsCmd);
  tar_angles_pub_ = createPublisher<tobas_msgs::msg::JointCommandArray>(topic::kJointPosCmd);

  // Register subscribers.
  drone_sub_ = createSubscriber(topic::kDrone, &self::droneCb, this, ros2::qos::RetainedStateQoS());
  tree_sub_ = createSubscriber(topic::kKdlTree, &self::treeCb, this, ros2::qos::RetainedStateQoS());
  arming_sub_ = createSubscriber(topic::kArming, &self::armingCb, this);
  air_pressure_sub_ = createSubscriber(topic::kAirPressure, &self::airPressureCb, this);
  odom_sub_ = createSubscriber(topic::kOdometry, &self::odomCb, this);
  cmd_sub_ = createSubscriber(topic::kSpeedRollDpitchCmd, &self::commandCb, this);

  // Register timers.
  check_topics_timer_ = createTimer(kCheckTopicsPeriod, &self::checkTopicsTimerCb, this);
}

void ControllerNode::initialize()
{
  mass_holder_.updateInternalDataStructures();
  eom_.updateInternalDataStructures();

  q_0_.resize(tree_.getNrOfJoints());
  q_0_.setZero();

  // State-variable scales
  lqd_.state_scale.resize(eom_.kStateSize);
  lqd_.state_scale(eom_.kStateIdx_u) = eom_.trimCondition().takeOffSpeed(st::kStandardAirDensity);
  lqd_.state_scale(eom_.kStateIdx_alpha) = drone_.fixed_wing->vehicle.alpha_limit.range();
  lqd_.state_scale(eom_.kStateIdx_beta) = M_PI_4;
  lqd_.state_scale(eom_.kStateIdx_phi) = M_PI_4;
  lqd_.state_scale(eom_.kStateIdx_theta) = M_PI_4;
  lqd_.state_scale(eom_.kStateIdx_p) = M_PI;
  lqd_.state_scale(eom_.kStateIdx_q) = M_PI;
  lqd_.state_scale(eom_.kStateIdx_r) = M_PI;

  // Control-input scales
  lqd_.input_scale.resize(eom_.inputSize());
  const auto thrust_scale = mass_holder_.getMass() * st::kGravity / drone_.prop->numRotors();
  lqd_.input_scale.head(drone_.prop->numRotors()).fill(thrust_scale);
  lqd_.input_scale.tail(drone_.fixed_wing->numControlSurfaces()).fill(M_PI);

  lqd_.state_weight.resize(eom_.kStateSize);
  lqd_.input_weight.resize(eom_.inputSize());
  lqd_.input_rate_weight.resize(eom_.inputSize());
  lqd_.current_state.resize(eom_.kStateSize);
  lqd_.target_state.resize(eom_.kStateSize);
  lqd_.last_input = Eigen::VectorXd::Zero(eom_.inputSize());

  updateParameters();

  is_initialized_ = true;
}

void ControllerNode::updateCurrentStateVector()
{
  const auto& trim = eom_.trimCondition();
  const auto [roll, pitch, _] = odom_frd_.frame.M.getRPY();

  // TODO: Also consider lateral trim.
  lqd_.current_state(eom_.kStateIdx_u) = odom_frd_.twist.vel.x() - trim.u();
  lqd_.current_state(eom_.kStateIdx_alpha) = angleOfAttack(odom_frd_.twist.vel.data) - trim.alpha();
  lqd_.current_state(eom_.kStateIdx_beta) = angleOfSideSlip(odom_frd_.twist.vel.data);
  lqd_.current_state(eom_.kStateIdx_phi) = roll;
  lqd_.current_state(eom_.kStateIdx_theta) = pitch - trim.theta();
  lqd_.current_state(eom_.kStateIdx_p) = odom_frd_.twist.rot.x();
  lqd_.current_state(eom_.kStateIdx_q) = odom_frd_.twist.rot.y();
  lqd_.current_state(eom_.kStateIdx_r) = odom_frd_.twist.rot.z();
}

void ControllerNode::updateSetStateVector()
{
  const auto& trim = eom_.trimCondition();

  // Compute target thrust after applying velocity limits to avoid stall.
  const auto rho = st::pressureToDensity(air_pressure_->pressure);
  const auto tar_speed = trim.speedLimit(rho).clamp(cmd_frd_.speed);
  const auto tar_u = tar_speed * std::cos(eom_.trimCondition().alpha());

  lqd_.target_state(eom_.kStateIdx_u) = tar_u - trim.u();
  lqd_.target_state(eom_.kStateIdx_alpha) = 0.0;
  lqd_.target_state(eom_.kStateIdx_beta) = 0.0;
  lqd_.target_state(eom_.kStateIdx_phi) = cmd_frd_.roll;
  lqd_.target_state(eom_.kStateIdx_theta) = cmd_frd_.delta_pitch;
  lqd_.target_state(eom_.kStateIdx_p) = 0.0;
  lqd_.target_state(eom_.kStateIdx_q) = 0.0;
  lqd_.target_state(eom_.kStateIdx_r) = 0.0;
}

void ControllerNode::publishThrusts(const builtin_interfaces::msg::Time& _stamp, const Eigen::VectorXd& _thrusts)
{
  assert(static_cast<size_t>(_thrusts.size()) == drone_.prop->numRotors());

  auto thrusts_msg = std::make_unique<tobas_msgs::msg::RotorThrustArray>();
  thrusts_msg->header.stamp = _stamp;

  for (const auto& [idx, elem] : std::views::enumerate(drone_.prop->rotors)) {
    thrusts_msg->thrusts.emplace_back();
    thrusts_msg->thrusts.back().link_name = elem.first;
    thrusts_msg->thrusts.back().thrust = std::max(_thrusts(idx), 0.0);
  }

  tar_thrusts_pub_->publish(std::move(thrusts_msg));
}

void ControllerNode::publishDeflections(const builtin_interfaces::msg::Time& _stamp, const Eigen::VectorXd& _deflections)
{
  assert(static_cast<size_t>(_deflections.size()) == drone_.fixed_wing->numControlSurfaces());

  auto tar_angles_msg = std::make_unique<tobas_msgs::msg::JointCommandArray>();
  tar_angles_msg->header.stamp = _stamp;

  for (const auto& [idx, cs_item] : std::views::enumerate(drone_.fixed_wing->control_surfaces)) {
    const auto& link_name = cs_item.first;
    const auto& joint = tree_.getSegment(link_name)->second.segment.joint();

    tar_angles_msg->commands.emplace_back();
    tar_angles_msg->commands.back().name = joint.name;
    tar_angles_msg->commands.back().data = _deflections(idx);
  }

  tar_angles_pub_->publish(std::move(tar_angles_msg));
}

bool ControllerNode::isCommandAccepted(const tobas_command_msgs::msg::Priority& _priority)
{
  if (!topics_received_) {
    TOBAS_WARN_THROTTLE(kIgnoreCmdMsgPeriod, "The command is ignored because some topics have not been received yet.");
    return false;
  }

  if (!arming_->data) {
    TOBAS_WARN_THROTTLE(kIgnoreCmdMsgPeriod, "The command is ignored because the vehicle is disarmed.");
    return false;
  }

  if (!cmd_priority_handler_.update(_priority.data, now())) {
    TOBAS_WARN_THROTTLE(kIgnoreCmdMsgPeriod, "The command is ignored because of the its priority.");
    return false;
  }

  return true;
}

void ControllerNode::updateForwardSpeedWeight()
{
  lqd_.state_weight(eom_.kStateIdx_u) = params_.forward_speed_weight;
}

void ControllerNode::updateAlphaWeight()
{
  lqd_.state_weight(eom_.kStateIdx_alpha) = params_.alpha_weight;
}

void ControllerNode::updateBetaWeight()
{
  lqd_.state_weight(eom_.kStateIdx_beta) = params_.beta_weight;
}

void ControllerNode::updateAttitudeWeight()
{
  lqd_.state_weight(eom_.kStateIdx_phi) = params_.attitude_weight;
  lqd_.state_weight(eom_.kStateIdx_theta) = params_.attitude_weight;
}

void ControllerNode::updateAngularVelicityWeight()
{
  lqd_.state_weight(eom_.kStateIdx_p) = params_.angular_velocity_weight;
  lqd_.state_weight(eom_.kStateIdx_q) = params_.angular_velocity_weight;
  lqd_.state_weight(eom_.kStateIdx_r) = params_.angular_velocity_weight;
}

void ControllerNode::updateThrustWeightLog10()
{
  const auto weight = exp10(params_.thrust_weight_log10);
  lqd_.input_weight.head(drone_.prop->numRotors()).fill(weight);
}

void ControllerNode::updateThrustRateWeightLog10()
{
  const auto weight = exp10(params_.thrust_rate_weight_log10);
  lqd_.input_rate_weight.head(drone_.prop->numRotors()).fill(weight);
}

void ControllerNode::updateDeflectionWeightLog10()
{
  const auto weight = exp10(params_.deflection_weight_log10);
  lqd_.input_weight.tail(drone_.fixed_wing->numControlSurfaces()).fill(weight);
}

void ControllerNode::updateDeflectionRateWeightLog10()
{
  const auto weight = exp10(params_.deflection_rate_weight_log10);
  lqd_.input_rate_weight.tail(drone_.fixed_wing->numControlSurfaces()).fill(weight);
}

void ControllerNode::updateParameters()
{
  updateForwardSpeedWeight();
  updateAlphaWeight();
  updateBetaWeight();
  updateAttitudeWeight();
  updateAngularVelicityWeight();
  updateThrustWeightLog10();
  updateThrustRateWeightLog10();
  updateDeflectionWeightLog10();
  updateDeflectionRateWeightLog10();
}

void ControllerNode::forwardSpeedWeightCb(long _p)
{
  params_.forward_speed_weight = _p;
  if (is_initialized_) {
    updateForwardSpeedWeight();
  }
}

void ControllerNode::alphaWeightCb(long _p)
{
  params_.alpha_weight = _p;
  if (is_initialized_) {
    updateAlphaWeight();
  }
}

void ControllerNode::betaWeightCb(long _p)
{
  params_.beta_weight = _p;
  if (is_initialized_) {
    updateBetaWeight();
  }
}

void ControllerNode::attitudeWeightCb(long _p)
{
  params_.attitude_weight = _p;
  if (is_initialized_) {
    updateAttitudeWeight();
  }
}

void ControllerNode::angularVelicityWeightCb(long _p)
{
  params_.angular_velocity_weight = _p;
  if (is_initialized_) {
    updateAngularVelicityWeight();
  }
}

void ControllerNode::thrustWeightLog10Cb(long _p)
{
  params_.thrust_weight_log10 = _p;
  if (is_initialized_) {
    updateThrustWeightLog10();
  }
}

void ControllerNode::thrustRateWeightLog10Cb(long _p)
{
  params_.thrust_rate_weight_log10 = _p;
  if (is_initialized_) {
    updateThrustRateWeightLog10();
  }
}

void ControllerNode::deflectionWeightLog10Cb(long _p)
{
  params_.deflection_weight_log10 = _p;
  if (is_initialized_) {
    updateDeflectionWeightLog10();
  }
}

void ControllerNode::deflectionRateWeightLog10Cb(long _p)
{
  params_.deflection_rate_weight_log10 = _p;
  if (is_initialized_) {
    updateDeflectionRateWeightLog10();
  }
}

void ControllerNode::droneCb(const Drone::ConstSharedPtr& _drone)
{
  drone_ = *_drone;
  drone_received_ = true;

  if (drone_received_ && tree_received_) {
    initialize();
  }
}

void ControllerNode::treeCb(const kdl::Tree::ConstSharedPtr& _tree)
{
  tree_ = *_tree;
  tree_received_ = true;

  if (drone_received_ && tree_received_) {
    initialize();
  }
}

void ControllerNode::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  arming_ = _arming;

  if (!_arming->data) {
    cmd_flu_.reset();
    lqd_.last_input.setZero();
  }
}

void ControllerNode::airPressureCb(const tobas_msgs::msg::FluidPressure::ConstSharedPtr& _pressure)
{
  air_pressure_ = _pressure;
}

void ControllerNode::odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom_flu)
{
  if (!odom_flu_) {
    odom_flu_ = _odom_flu;
    return;
  }

  // Compute elapsed time and update odometry.
  const auto dt = (_odom_flu->header.stamp - odom_flu_->header.stamp).seconds();
  odom_flu_ = _odom_flu;

  // Skip if no command is available.
  if (!cmd_flu_) {
    return;
  }

  // FLU -> FRD
  odometryFluToFrd(odom_flu_->odom.odom, odom_frd_);
  speedRollDeltaPitchFluToFrd(*cmd_flu_, cmd_frd_);

  // Update the state equation using the current velocity.
  const auto rho = st::pressureToDensity(air_pressure_->pressure);
  switch (eom_.update(odom_frd_.twist.vel.norm(), rho, q_0_)) {
    case SolverI::kNoError:
      break;
    case SolverI::kWarn:
      TOBAS_WARN(eom_.errorMessage());
      break;
    case SolverI::kError:
      TOBAS_ERROR(eom_.errorMessage());
      return;
    default:
      TOBAS_WARN("Unknown error code from MicroDisturbanceEoM.");
      break;
  }

  lqd_.dynamics.A = eom_.A();
  lqd_.dynamics.B = eom_.B();

  updateCurrentStateVector();
  updateSetStateVector();

  // Compute the optimal control input.
  const auto du = lqd_.solve(dt);
  if (!du) {
    TOBAS_FATAL("Failed to solve LQD: ", du.error());
    return;
  }
  const Eigen::VectorXd u = eom_.trimInput() + *du;

  const Eigen::VectorXd thrusts = u.head(drone_.prop->numRotors());
  const Eigen::VectorXd deflections = u.tail(drone_.fixed_wing->numControlSurfaces());

  // Publish commands.
  publishThrusts(_odom_flu->header.stamp, thrusts);
  publishDeflections(_odom_flu->header.stamp, deflections);
}

void ControllerNode::commandCb(const tobas_command_msgs::msg::SpeedRollDeltaPitch::ConstSharedPtr& _cmd_flu)
{
  if (!isCommandAccepted(_cmd_flu->priority)) {
    return;
  }

  cmd_flu_ = _cmd_flu;
}

void ControllerNode::checkTopicsTimerCb()
{
  if (!drone_received_) {
    TOBAS_WARN("Waiting for '", topic::kDrone, "'.");
    return;
  }

  if (!tree_received_) {
    TOBAS_WARN("Waiting for '", topic::kKdlTree, "'.");
    return;
  }

  if (!air_pressure_) {
    TOBAS_WARN("Waiting for '", topic::kAirPressure, "'.");
    return;
  }

  if (!odom_flu_) {
    TOBAS_WARN("Waiting for '", topic::kOdometry, "'.");
    return;
  }

  topics_received_ = true;
  check_topics_timer_->cancel();
}
}  // namespace tobas::fixed_wing

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::fixed_wing::ControllerNode)
