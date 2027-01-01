// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.
// Source: https://github.com/ethz-asl/rotors_simulator/blob/HEAD/rotors_gazebo_plugins/src/gazebo_motor_model.cpp
// Modified by Tobas, Inc.

/*
 * Copyright 2015 Fadri Furrer, ASL, ETH Zurich, Switzerland
 * Copyright 2015 Michael Burri, ASL, ETH Zurich, Switzerland
 * Copyright 2015 Mina Kamel, ASL, ETH Zurich, Switzerland
 * Copyright 2015 Janosch Nikolic, ASL, ETH Zurich, Switzerland
 * Copyright 2015 Markus Achtelik, ASL, ETH Zurich, Switzerland
 * Copyright 2016 Geoffrey Hunter <gbmhunter@gmail.com>
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0

 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.M
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#include <cmath>
#include <optional>

#include <gz/sim/Joint.hh>
#include <gz/sim/Link.hh>
#include <gz/sim/Model.hh>
#include <gz/sim/components/AngularVelocity.hh>
#include <gz/sim/components/Inertial.hh>
#include <gz/sim/components/JointAxis.hh>
#include <gz/sim/components/JointVelocity.hh>
#include <gz/sim/components/LinearVelocity.hh>
#include <gz/sim/components/Pose.hh>

#include <tobas_constants/throttle.hpp>
#include <tobas_dsp/first_order_lag.hpp>
#include <tobas_gazebo_common/constants.hpp>
#include <tobas_gazebo_conversions/gazebo_kdl.hpp>
#include <tobas_gazebo_conversions/gazebo_ros.hpp>
#include <tobas_gazebo_tools/utils.hpp>
#include <tobas_math/core.hpp>
#include <tobas_path_tools/join.hpp>
#include <tobas_ros2_tools/time.hpp>

#include <std_srvs/srv/trigger.hpp>

#include <tobas_gazebo_msgs/msg/rotor_debug.hpp>
#include <tobas_gazebo_msgs/msg/rotor_state.hpp>
#include <tobas_gazebo_msgs/msg/throttle.hpp>
#include <tobas_msgs/msg/battery.hpp>
#include <tobas_msgs/msg/rotor_state.hpp>
#include <tobas_msgs_adapter/wind.hpp>

#include "tobas_gazebo_system_plugins/common/common.hpp"
#include "tobas_gazebo_system_plugins/node_name.hpp"
#include "tobas_gazebo_system_plugins/rate_manager.hpp"
#include "tobas_gazebo_system_plugins/sdf.hpp"

namespace ch = std::chrono;
namespace cmp = gz::sim::components;

namespace tobas::gazebo
{
/** Simulates ESC, rotor and propeller. */
class GazeboElectricPropulsionSystemPlugin : public BaseNode,
                                             public gz::sim::System,
                                             public gz::sim::ISystemConfigure,
                                             public gz::sim::ISystemPreUpdate
{
  using self = GazeboElectricPropulsionSystemPlugin;
  using clock = ch::steady_clock;
  using BreakSrv = std_srvs::srv::Trigger;

public:
  explicit GazeboElectricPropulsionSystemPlugin();

  void Configure(
    const gz::sim::Entity& _model_entity,
    const sdf::ElementConstPtr& _sdf,
    gz::sim::EntityComponentManager& _ecm,
    gz::sim::EventManager&) override;

  void PreUpdate(const gz::sim::UpdateInfo& _info, gz::sim::EntityComponentManager& _ecm) override;

private:
  std::string link_name_;
  struct Param
  {
    double kv;                   ///< [rad/s/V]
    double resistance;           ///< [Ω]
    size_t num_blades;           ///< [-]
    double motor_const;          ///< [N/(rad/s)^2]
    double moment_const;         ///< [m]
    double drag_const;           ///< [N*s^2/rad/m]
    double thrust_scale_factor;  ///< [-] Ratio of applied thrust to nominal thrust.
    int direction;               ///< Turning direction: 1(CCW) or -1(CW)
    double max_cont_current;     ///< [A] Continuous ESC current rating.
    double thermal_time_const;   ///< [s] ESC heating and cooling time constant.
    size_t publish_state_rate;   ///< [Hz]
    double vib_force_coef;       ///< [-]
    double vib_force_var_rate;   ///< [-]
    bool apply_horizontal_force;
    bool apply_inertial_moment;
    bool apply_coriolis_moment;
  } param_;

  double throt_ = 0.0;  ///< [0, 1]
  double vel_ = 0.0;    ///< [rad/s]
  double pos_ = 0.0;    ///< [rad]
  tobas_msgs::msg::Battery::ConstSharedPtr battery_gt_;
  gz::math::Vector3d wind_vel_W_ = gz::math::Vector3d::Zero;  ///< [m/s]
  clock::duration prev_sim_time_;
  clock::duration last_cmd_time_;  ///< Time when the last throttle command was issued
  bool is_intact_ = true;
  dsp::FirstOrderLag<double> esc_thermal_model_;  ///< Normalized ESC thermal load; limit is 1.0.
  std::optional<RateManager> publish_state_rate_manager_;

  // Random
  std::random_device rnd_dev_;
  std::mt19937 rnd_gen_;
  RiceDistribution rice_;

  // Gazebo objects
  gz::sim::Joint joint_;
  gz::sim::Link link_;
  gz::sim::Link parent_link_;
  const cmp::JointAxis* jnt_axis_;
  const cmp::JointVelocity* jnt_vel_;
  const cmp::WorldPose* pose_W_;
  const cmp::WorldLinearVelocity* linvel_W_;
  const cmp::WorldAngularVelocity* angvel_W_;
  const cmp::Inertial* inertial_;

  // Publishers
  ros2::PublisherPtr<tobas_msgs::msg::RotorState> state_pub_;
  ros2::PublisherPtr<tobas_gazebo_msgs::msg::RotorState> state_gt_pub_;
  ros2::PublisherPtr<tobas_gazebo_msgs::msg::RotorDebug> debug_pub_;

  // Subscribers
  ros2::SubscriberPtr<tobas_gazebo_msgs::msg::Throttle> throttle_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Battery> battery_gt_sub_;
  ros2::SubscriberPtr<tobas_msgs::Wind> wind_gt_sub_;

  // Services
  ros2::ServiceServerPtr<BreakSrv> break_ss_;

  void getSdfParams(const sdf::ElementConstPtr& _sdf);
  void registerRosInterfaces();

  double velocitySim() const;
  double computeNextVelocity(double _dt) const;
  void failRotor();

  void throttleCmdCb(const tobas_gazebo_msgs::msg::Throttle::ConstSharedPtr& _throttle);
  void batteryGtCb(const tobas_msgs::msg::Battery::ConstSharedPtr& _battery_gt);
  void windSpeedGtCb(const tobas_msgs::Wind::ConstSharedPtr& _wind_gt);

  void breakCb(const BreakSrv::Request::ConstSharedPtr& _req, const BreakSrv::Response::SharedPtr& _res);
};

GazeboElectricPropulsionSystemPlugin::GazeboElectricPropulsionSystemPlugin() : rnd_gen_(rnd_dev_())
{
}

void GazeboElectricPropulsionSystemPlugin::Configure(
  const gz::sim::Entity& _model_entity,
  const sdf::ElementConstPtr& _sdf,
  gz::sim::EntityComponentManager& _ecm,
  gz::sim::EventManager&)
{
  link_name_ = _sdf->Get<std::string>("linkName");
  initialize("gazebo_" + sanitizeNodeName(link_name_) + "_controller_plugin", _sdf);
  getSdfParams(_sdf);

  esc_thermal_model_.setTimeConstant(param_.thermal_time_const);
  publish_state_rate_manager_.emplace(param_.publish_state_rate);
  rice_ = RiceDistribution(1.0, param_.vib_force_var_rate);

  // Get robot model.
  const gz::sim::Model model(_model_entity);
  if (!model.Valid(_ecm)) {
    TOBAS_EXIT("Failed to find model.");
  }

  // Get joint.
  const auto joint_entity = findJointWithChildLink(_ecm, link_name_);
  if (joint_entity == gz::sim::kNullEntity) {
    TOBAS_EXIT("Failed to find the parent joint of rotor link '", link_name_, "'.");
  }
  joint_ = gz::sim::Joint(joint_entity);
  if (!joint_.Valid(_ecm)) {
    TOBAS_EXIT("Failed to find rotor link '", link_name_, "'.");
  }

  // Get joint name.
  const auto joint_name = *joint_.Name(_ecm);

  // Check joint type.
  const auto joint_type = *joint_.Type(_ecm);
  if (joint_type != sdf::JointType::CONTINUOUS && joint_type != sdf::JointType::REVOLUTE) {
    TOBAS_EXIT("Joint '", joint_name, "' is not a rotating joint.");
  }

  // Get child link.
  const auto link_entity = model.LinkByName(_ecm, link_name_);
  link_ = gz::sim::Link(link_entity);
  if (!link_.Valid(_ecm)) {
    TOBAS_EXIT("Failed to find the child link '", link_name_, "'.");
  }

  // Get parent link.
  const auto parent_link_name = *joint_.ParentLinkName(_ecm);
  const auto parent_link_entity = model.LinkByName(_ecm, parent_link_name);
  parent_link_ = gz::sim::Link(parent_link_entity);
  if (!parent_link_.Valid(_ecm)) {
    TOBAS_EXIT("Failed to find the parent link '", parent_link_name, "'.");
  }

  // Create necessary components.
  jnt_axis_ = getComponent<cmp::JointAxis>(joint_entity, _ecm);
  jnt_vel_ = getComponent<cmp::JointVelocity>(joint_entity, _ecm);
  pose_W_ = getComponent<cmp::WorldPose>(link_entity, _ecm);
  linvel_W_ = getComponent<cmp::WorldLinearVelocity>(link_entity, _ecm);
  angvel_W_ = getComponent<cmp::WorldAngularVelocity>(link_entity, _ecm);
  inertial_ = getComponent<cmp::Inertial>(link_entity, _ecm);

  // Register ROS interfaces.
  registerRosInterfaces();
}

void GazeboElectricPropulsionSystemPlugin::PreUpdate(
  const gz::sim::UpdateInfo& _info,
  gz::sim::EntityComponentManager& _ecm)
{
  if (_info.paused || _info.dt <= clock::duration::zero()) {
    return;
  }

  // Update the previous simulation step time.
  prev_sim_time_ = _info.simTime;

  // Check topics.
  if (!battery_gt_) {
    if (_info.simTime > kCheckTopicWarnStartTime) {
      TOBAS_WARN_THROTTLE(kWarnPeriod, "Battery message has not been received yet.");
    }
    return;
  }

  // Force the motor to stop after a fixed time has elapsed since the last throttle command was issued.
  constexpr double kAutoStopTimeout = 0.5;  // [s]
  const auto secs_from_last_cmd = ch::duration<double>(_info.simTime - last_cmd_time_).count();
  if (secs_from_last_cmd > kAutoStopTimeout) {
    throt_ = 0.0;
  }

  // Compute time after previous simulation time.
  const auto dt = ch::duration<double>(_info.dt).count();

  // Check aliasing.
  if (std::abs(velocitySim() * dt) > M_PI) {
    TOBAS_WARN_THROTTLE(kWarnPeriod, "Aliasing on motor '", link_name_, "' might occur. Lower simulation time step.");
  }

  // Estimate motor current from the aerodynamic load torque.
  const auto nominal_thrust = param_.motor_const * math::sqr(vel_);
  const auto effective_thrust = param_.thrust_scale_factor * nominal_thrust;
  const auto torque = param_.moment_const * nominal_thrust;
  const auto kt = 1.0 / param_.kv;
  const auto current = torque / kt;
  if (current > param_.max_cont_current) {
    TOBAS_WARN_THROTTLE(
      kWarnPeriod, "The ESC current of rotor '", link_name_, "' exceeds its continuous current rating.");
  }

  // Allow brief overloads and account for cooling before advancing the motor.
  // A failed ESC is no longer energized, so its thermal load only decays.
  const auto equilibrium_load = is_intact_ ? math::sqr(current / param_.max_cont_current) : 0.0;
  esc_thermal_model_.update(equilibrium_load, dt);
  const auto thermal_load = esc_thermal_model_.getValue();
  if (is_intact_ && thermal_load > 1.0) {
    failRotor();
    TOBAS_FATAL("The ESC of rotor '", link_name_, "' has been severely damaged by overcurrent.");
  }

  // Match the acceleration reaction to the velocity command for this physics step.
  const auto next_vel = computeNextVelocity(dt);
  const auto acc = (next_vel - vel_) / dt;
  const auto sim_vel = jnt_vel_->Data().front();
  const auto next_sim_vel = next_vel / kRotorSpeedSlowdownSim;
  const auto sim_acc = (next_sim_vel - sim_vel) / dt;

  // Get joint axes.
  const auto& R_W_L = pose_W_->Data().Rot();
  const auto& axis_L = jnt_axis_->Data().Xyz();
  const auto axis_W = R_W_L.RotateVector(axis_L);

  // Inertial moment
  // Gazebo already generates the reaction for the physical joint motion.
  // Only add the missing reaction between real and simulated spin.
  const auto I_W = *link_.WorldInertiaMatrix(_ecm);  // Assume the center of gravity lies on the rotation axis.
  const auto inertial_moment_W = -(I_W * ((acc - sim_acc) * axis_W));
  if (param_.apply_inertial_moment) {
    parent_link_.AddWorldWrench(_ecm, gz::math::Vector3d::Zero, inertial_moment_W);
  }

  // Coriolis moment (Gyro effect)
  const auto L_W = I_W * ((vel_ - sim_vel) * axis_W);  // Missing spin angular momentum.
  const auto coriolis_moment_W = -angvel_W_->Data().Cross(L_W);
  if (param_.apply_coriolis_moment) {
    parent_link_.AddWorldWrench(_ecm, gz::math::Vector3d::Zero, coriolis_moment_W);
  }

  // Aerodynamic force: Thrust force
  const auto thrust_force_W = effective_thrust * axis_W;
  link_.AddWorldWrench(_ecm, thrust_force_W, gz::math::Vector3d::Zero);

  // Aerodynamic force: H-force
  const auto linvel_rel_W = linvel_W_->Data() - wind_vel_W_;
  const auto linvel_perp_W = linvel_rel_W - (linvel_rel_W.Dot(axis_W) * axis_W);
  const auto h_force_W = (-std::abs(vel_) * param_.drag_const) * linvel_perp_W;
  if (param_.apply_horizontal_force) {
    link_.AddWorldWrench(_ecm, h_force_W, gz::math::Vector3d::Zero);
  }

  // Aerodynamic moment: Drag torque
  const auto drag_moment_W = (-param_.direction * torque) * axis_W;
  parent_link_.AddWorldWrench(_ecm, gz::math::Vector3d::Zero, drag_moment_W);

  // Publish the observed state.
  if (publish_state_rate_manager_->update(_info.simTime)) {
    auto state_msg_obs = std::make_unique<tobas_msgs::msg::RotorState>();
    state_msg_obs->link_name = link_name_;
    if (is_intact_) {
      state_msg_obs->speed = param_.direction * vel_;
      state_msg_obs->thrust = nominal_thrust;
      state_msg_obs->status = tobas_msgs::msg::RotorState::NO_ERROR;
    }
    else {
      state_msg_obs->speed = NAN;
      state_msg_obs->thrust = NAN;
      state_msg_obs->status = tobas_msgs::msg::RotorState::COMMUNICATION_FAILURE;
    }
    state_pub_->publish(std::move(state_msg_obs));
  }

  // Publish the ground-truth state.
  // TODO: Analyze frequency-domain results from the real IMU and build a more accurate vibration model, including harmonic frequencies.
  auto state_msg_gt = std::make_unique<tobas_gazebo_msgs::msg::RotorState>();
  ros2::timeChronoToMsg(_info.simTime, state_msg_gt->header.stamp);
  state_msg_gt->rotation_speed = param_.direction * vel_;
  state_msg_gt->current = current;
  state_msg_gt->vibration_force = param_.vib_force_coef * nominal_thrust * std::sin(pos_) * rice_(rnd_gen_);
  state_gt_pub_->publish(std::move(state_msg_gt));

  // Publish the debug information. Moments are the applied corrections, excluding Gazebo's physical reaction.
  auto debug_msg = std::make_unique<tobas_gazebo_msgs::msg::RotorDebug>();
  ros2::timeChronoToMsg(_info.simTime, debug_msg->header.stamp);
  debug_msg->position = pos_;
  debug_msg->velocity = vel_;
  debug_msg->acceleration = acc;
  debug_msg->esc_thermal_load = thermal_load;
  vectorGazeboToRos(inertial_moment_W, debug_msg->inertia_moment);
  vectorGazeboToRos(coriolis_moment_W, debug_msg->coriolis_moment);
  vectorGazeboToRos(thrust_force_W, debug_msg->thrust_force);
  vectorGazeboToRos(h_force_W, debug_msg->h_force);
  vectorGazeboToRos(drag_moment_W, debug_msg->drag_momeent);
  debug_pub_->publish(std::move(debug_msg));

  // Integrate the current velocity before advancing to the next state.
  pos_ += vel_ * dt;
  vel_ = next_vel;
  joint_.SetVelocity(_ecm, { next_sim_vel });
}

void GazeboElectricPropulsionSystemPlugin::getSdfParams(const sdf::ElementConstPtr& _sdf)
{
  param_.kv = getSdfParam<double>(_sdf, "kv", kPositive);
  param_.resistance = getSdfParam<double>(_sdf, "internalResistance", kPositive);
  param_.num_blades = getSdfParam<size_t>(_sdf, "numberOfBlades", kPositive);

  param_.motor_const = getSdfParam<double>(_sdf, "motorConstant", kPositive);
  param_.moment_const = getSdfParam<double>(_sdf, "momentConstant", kPositive);
  param_.drag_const = getSdfParam<double>(_sdf, "dragConstant", kNonNegative);
  param_.thrust_scale_factor = getSdfParam<double>(_sdf, "thrustScaleFactor", 1.0, kPositive);

  if (!getTurningDirection(_sdf, param_.direction)) {
    TOBAS_EXIT("Failed to get turning direction.");
  }

  param_.max_cont_current = getSdfParam<double>(_sdf, "maxContinuousCurrent", kPositive);

  // From cold, 1.5 times the continuous current reaches the thermal limit in about 5 seconds (memo: 3-55).
  param_.thermal_time_const = getSdfParam<double>(_sdf, "thermalTimeConstant", 4.5, kPositive);

  param_.publish_state_rate = getSdfParam<size_t>(_sdf, "publishStateRate", 400UL, kNonNegative);
  param_.vib_force_coef = getSdfParam<double>(_sdf, "vibrationForceCoefficient", 1.5, kNonNegative);
  param_.vib_force_var_rate = getSdfParam<double>(_sdf, "vibrationForceVariationRate", 0.3, kNonNegative);

  param_.apply_horizontal_force = getSdfParam<bool>(_sdf, "applyHorizontalForce", true);
  param_.apply_inertial_moment = getSdfParam<bool>(_sdf, "applyInertialMoment", true);
  param_.apply_coriolis_moment = getSdfParam<bool>(_sdf, "applyCoriolisMoment", true);
}

void GazeboElectricPropulsionSystemPlugin::registerRosInterfaces()
{
  constexpr char kDebugTopicNS[] = "gazebo/rotor_debug";

  state_pub_ = createPublisher<tobas_msgs::msg::RotorState>(path::join(kRotorStateTopicNS, link_name_));
  state_gt_pub_ = createPublisher<tobas_gazebo_msgs::msg::RotorState>(path::join(kRotorStateGtTopicNS, link_name_));
  debug_pub_ = createPublisher<tobas_gazebo_msgs::msg::RotorDebug>(path::join(kDebugTopicNS, link_name_));

  throttle_sub_ = createSubscriber(path::join(kRotorThrottleCmdTopicNS, link_name_), &self::throttleCmdCb, this);
  battery_gt_sub_ = createSubscriber(kBatteryGtTopic, &self::batteryGtCb, this);
  wind_gt_sub_ = createSubscriber(kWindGtTopic, &self::windSpeedGtCb, this);

  break_ss_ = createService<BreakSrv>(path::join(kBreakRotorSrvNS, link_name_), &self::breakCb, this);
}

double GazeboElectricPropulsionSystemPlugin::velocitySim() const
{
  return vel_ / kRotorSpeedSlowdownSim;
}

double GazeboElectricPropulsionSystemPlugin::computeNextVelocity(double _dt) const
{
  // Motor inductance is often unknown, so use the fact that its product with Kv is roughly constant.
  // Because the ESC electronically suppresses current changes,
  // apparent inductance is much larger than the measured value, perhaps around 100 times.
  constexpr double L_KV = 2.0;

  // Motor dynamics coefficients (memo: 2-78).
  const auto a = 2.0 * L_KV * param_.moment_const * param_.motor_const;
  const auto b = param_.resistance * param_.kv * param_.moment_const * param_.motor_const;
  const auto c = 1.0 / param_.kv;

  // Compute applied voltage.
  const auto Ea = battery_gt_->voltage * throt_;

  // Compute rotational speed at the equilibrium point.
  const auto eq_speed = Ea == 0.0 ? 0.0 : (std::sqrt(math::sqr(c) + 4 * b * Ea) - c) / (2 * b);

  // Compute rotational speed at the next time.
  double next_speed;
  const auto cur_speed = std::max(param_.direction * vel_, 0.0);
  if (cur_speed < 1e-3) {
    // Because the motor moment of inertia is ignored, when the current speed is zero it theoretically converges to the
    // equilibrium point in zero time.
    next_speed = eq_speed;
  }
  else {
    // Compute rotational speed for the next step.
    const auto speed_rate = (Ea / cur_speed - b * cur_speed - c) / a;
    next_speed = cur_speed + speed_rate * _dt;

    // Clamp to the equilibrium point if the value overshoots it, such as when the velocity change is too large.
    if ((cur_speed - eq_speed) * (next_speed - eq_speed) < 0) {
      next_speed = eq_speed;
    }
  }

  return param_.direction * next_speed;
}

void GazeboElectricPropulsionSystemPlugin::failRotor()
{
  is_intact_ = false;
  throt_ = 0.0;
}

void GazeboElectricPropulsionSystemPlugin::throttleCmdCb(
  const tobas_gazebo_msgs::msg::Throttle::ConstSharedPtr& _throttle)
{
  constexpr double kMinBatteryVoltage = 3.0;  // [V]
  constexpr double kThrotLimitMargin = 1e-3;  // [-]

  // Ignore the command if battery information is unavailable or the voltage is too low.
  if (!battery_gt_ || battery_gt_->voltage < kMinBatteryVoltage) {
    return;
  }

  // Ignore the command if the propulsion system is broken.
  if (!is_intact_) {
    return;
  }

  // Update the time when the last command was received.
  last_cmd_time_ = prev_sim_time_;

  // Limit the range and update throttle.
  if (_throttle->data < kMinThrot - kThrotLimitMargin || kMaxThrot + kThrotLimitMargin < _throttle->data) {
    TOBAS_ERROR("The commanded throttle ", _throttle->data, " is out of range.");
  }
  throt_ = std::clamp(_throttle->data, kMinThrot, kMaxThrot);
}

void GazeboElectricPropulsionSystemPlugin::batteryGtCb(const tobas_msgs::msg::Battery::ConstSharedPtr& _battery_gt)
{
  battery_gt_ = _battery_gt;
}

void GazeboElectricPropulsionSystemPlugin::windSpeedGtCb(const tobas_msgs::Wind::ConstSharedPtr& _wind_gt)
{
  vectorKDLToGazebo(_wind_gt->vel, wind_vel_W_);
}

void GazeboElectricPropulsionSystemPlugin::breakCb(
  const BreakSrv::Request::ConstSharedPtr&,
  const BreakSrv::Response::SharedPtr& _res)
{
  if (is_intact_) {
    failRotor();
    _res->message = "Rotor '" + link_name_ + "' has been broken.";
  }
  else {
    _res->message = "Rotor '" + link_name_ + "' is already broken.";
  }

  _res->success = true;
}
}  // namespace tobas::gazebo

GZ_ADD_PLUGIN(
  tobas::gazebo::GazeboElectricPropulsionSystemPlugin,
  gz::sim::System,
  gz::sim::ISystemConfigure,
  gz::sim::ISystemPreUpdate)
