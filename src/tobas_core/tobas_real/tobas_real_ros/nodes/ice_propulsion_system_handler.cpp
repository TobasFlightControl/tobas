// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <memory>

#include <tobas_constants/pwm_key.hpp>
#include <tobas_constants/time.hpp>
#include <tobas_node/node.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_tools/control_latency_publisher.hpp>

#include <tobas_drone_msgs_adapter/drone.hpp>
#include <tobas_msgs/msg/engine_state.hpp>
#include <tobas_msgs/msg/ice_propulsion_system_command.hpp>
#include <tobas_msgs/msg/pwm_array.hpp>
#include <tobas_msgs/msg/rotor_state_array.hpp>

namespace tobas::real
{
class IcePropulsionSystemHandlerNode : public BaseNode
{
  using self = IcePropulsionSystemHandlerNode;
  using super = BaseNode;

public:
  explicit IcePropulsionSystemHandlerNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  Drone::ConstSharedPtr drone_;
  IcePropulsionSystemConfig::ConstSharedPtr iprop_;

  std::map<std::string, double> pitch_angles_;
  bool is_commanded_ = false;

  ros2::PublisherPtr<tobas_msgs::msg::PwmArray> pwms_pub_;
  ros2::PublisherPtr<tobas_msgs::msg::RotorStateArray> rotor_states_pub_;
  ControlLatencyPublisher latency_pub_;

  ros2::SubscriberPtr<Drone> drone_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::EngineState> engine_state_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::IcePropulsionSystemCommand> ice_cmd_sub_;

  ros2::TimerPtr auto_stop_timer_;

  void stopActuator();

  void droneCb(const Drone::ConstSharedPtr& _drone);
  void engineStateCb(const tobas_msgs::msg::EngineState::ConstSharedPtr& _engine_state);
  void iceCommandCb(const tobas_msgs::msg::IcePropulsionSystemCommand::ConstSharedPtr& _ice_cmd);

  void autoStopTimerCb();
};

IcePropulsionSystemHandlerNode::IcePropulsionSystemHandlerNode(const rclcpp::NodeOptions& _options)
  : super("real_ice_propulsion_system_handler", nodeOptions_Default(_options)), latency_pub_(this)
{
  drone_sub_ = createSubscriber(topic::kDrone, &self::droneCb, this, ros2::qos::RetainedStateQoS());
}

void IcePropulsionSystemHandlerNode::stopActuator()
{
  // Create command message.
  auto pwms = std::make_unique<tobas_msgs::msg::PwmArray>();

  // Engine
  switch (iprop_->engine.hw_iface) {
    case HardwareInterface::kPwm: {
      const auto& pwm_cfg = drone_->pwms.at(pwm_key::kEngineThrottleKey);
      pwms->pwms.emplace_back();
      pwms->pwms.back().channel = pwm_cfg.channel;
      pwms->pwms.back().period = pwm_cfg.periodFromValue(0.0);
      break;
    }
    case HardwareInterface::kOther: {
      break;
    }
    default: {
      TOBAS_ERROR("The hardware interface of engine throttle is invalid: ", static_cast<int>(iprop_->engine.hw_iface));
      break;
    }
  }

  // Pitch angles
  for (const auto& [_, rotor] : iprop_->rotors) {
    const auto irotor = std::static_pointer_cast<IceRotorConfig>(rotor);

    // Set current pitch angle.
    pitch_angles_.at(irotor->link_name) = irotor->center_pitch;

    // Set command.
    switch (irotor->hw_iface) {
      case HardwareInterface::kPwm: {
        const auto& pwm_cfg = drone_->pwms.at(irotor->link_name);
        pwms->pwms.emplace_back();
        pwms->pwms.back().channel = pwm_cfg.channel;
        pwms->pwms.back().period = pwm_cfg.periodFromValue(irotor->center_pitch);
        break;
      }
      case HardwareInterface::kOther: {
        break;
      }
      default: {
        TOBAS_ERROR(
          "The hardware interface of variable pitch propeller '",
          irotor->link_name,
          "' is invalid: ",
          static_cast<int>(irotor->hw_iface));
        break;
      }
    }
  }

  // Publish command.
  if (!pwms->pwms.empty()) {
    pwms->header.stamp = now();
    pwms_pub_->publish(std::move(pwms));
  }
}

void IcePropulsionSystemHandlerNode::droneCb(const Drone::ConstSharedPtr& _drone)
{
  if (!_drone->prop) {
    return;
  }

  if (_drone->prop->type() != PropulsionSystem::kIce) {
    return;
  }

  drone_ = _drone;
  iprop_ = std::static_pointer_cast<IcePropulsionSystemConfig>(_drone->prop);

  // Initialize pitch angle map.
  pitch_angles_.clear();
  for (const auto& [_, rotor] : iprop_->rotors) {
    const auto irotor = std::static_pointer_cast<IceRotorConfig>(rotor);
    pitch_angles_[irotor->link_name] = irotor->center_pitch;
  }

  // Register publishers.
  pwms_pub_ = createPublisher<tobas_msgs::msg::PwmArray>(topic::kPwmCmd);
  rotor_states_pub_ = createPublisher<tobas_msgs::msg::RotorStateArray>(topic::kRotorStates);

  // Register subscribers.
  engine_state_sub_ = createSubscriber(topic::kEngineState, &self::engineStateCb, this);
  ice_cmd_sub_ = createSubscriber(topic::kIcePropulsionSystemCmd, &self::iceCommandCb, this);

  // Create timers.
  auto_stop_timer_ = createWallTimer(kCommandAutoResetTimeout, &self::autoStopTimerCb, this);
}

void IcePropulsionSystemHandlerNode::engineStateCb(const tobas_msgs::msg::EngineState::ConstSharedPtr& _engine_state)
{
  auto rotor_states = std::make_unique<tobas_msgs::msg::RotorStateArray>();
  rotor_states->header.stamp = _engine_state->header.stamp;

  for (const auto& [link_name, rotor] : iprop_->rotors) {
    const auto irotor = std::static_pointer_cast<IceRotorConfig>(rotor);

    rotor_states->states.emplace_back();
    rotor_states->states.back().link_name = link_name;
    rotor_states->states.back().speed = irotor->speedEngineToRotor(_engine_state->speed);
    rotor_states->states.back().thrust = irotor->thrustFromPitch(_engine_state->speed, pitch_angles_.at(link_name));
    rotor_states->states.back().status = tobas_msgs::msg::RotorState::NO_ERROR;
  }

  rotor_states_pub_->publish(std::move(rotor_states));
}

void IcePropulsionSystemHandlerNode::iceCommandCb(
  const tobas_msgs::msg::IcePropulsionSystemCommand::ConstSharedPtr& _ice_cmd)
{
  // Create command message.
  auto pwms = std::make_unique<tobas_msgs::msg::PwmArray>();

  // Engine
  switch (iprop_->engine.hw_iface) {
    case HardwareInterface::kPwm: {
      const auto& pwm_cfg = drone_->pwms.at(pwm_key::kEngineThrottleKey);
      pwms->pwms.emplace_back();
      pwms->pwms.back().channel = pwm_cfg.channel;
      pwms->pwms.back().period = pwm_cfg.periodFromValue(_ice_cmd->engine_throttle);
      break;
    }
    case HardwareInterface::kOther: {
      break;
    }
    default: {
      TOBAS_ERROR("The hardware interface of engine throttle is invalid: ", static_cast<int>(iprop_->engine.hw_iface));
      break;
    }
  }

  // Pitch angles
  for (const auto& elem : _ice_cmd->pitch_angles) {
    const auto& link_name = elem.link_name;
    auto cmd_angle = elem.angle;

    // Get rotor config.
    const auto rotor_it = iprop_->rotors.find(link_name);
    if (rotor_it == iprop_->rotors.end()) {
      TOBAS_ERROR("Rotor link '", link_name, "' is not found.");
      continue;
    }
    const auto irotor = std::static_pointer_cast<IceRotorConfig>(rotor_it->second);

    // Check pitch angle limit.
    if (!irotor->pitch_limit.inRange(cmd_angle)) {
      TOBAS_WARN_THROTTLE(
        kTypicalWarnPeriod,
        "Commanded pitch angle of propeller '",
        link_name,
        "' is out of its limit: ",
        cmd_angle,
        " ∉ ",
        irotor->pitch_limit);
      cmd_angle = irotor->pitch_limit.clamp(cmd_angle);
    }

    // Set current pitch angle.
    pitch_angles_.at(link_name) = cmd_angle;

    // Set command.
    switch (irotor->hw_iface) {
      case HardwareInterface::kPwm: {
        const auto& pwm_cfg = drone_->pwms.at(link_name);
        pwms->pwms.emplace_back();
        pwms->pwms.back().channel = pwm_cfg.channel;
        pwms->pwms.back().period = pwm_cfg.periodFromValue(cmd_angle);
        break;
      }
      case HardwareInterface::kOther: {
        break;
      }
      default: {
        TOBAS_ERROR(
          "The hardware interface of variable pitch propeller '",
          link_name,
          "' is invalid: ",
          static_cast<int>(irotor->hw_iface));
        break;
      }
    }
  }

  // Publish command.
  if (!pwms->pwms.empty()) {
    pwms->header.stamp = _ice_cmd->header.stamp;
    pwms_pub_->publish(std::move(pwms));
  }

  // Publish control latency.
  latency_pub_.publish(_ice_cmd->header.stamp);

  // Reset timeout timer.
  auto_stop_timer_->reset();

  // Now the propulsion system is commanded.
  is_commanded_ = true;
}

void IcePropulsionSystemHandlerNode::autoStopTimerCb()
{
  stopActuator();

  if (is_commanded_) {
    is_commanded_ = false;
    TOBAS_INFO(
      "ICE propulsion system is automatically stopped because ",
      kCommandAutoResetTimeout,
      " have elapsed since the last command.");
  }
}
}  // namespace tobas::real

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::real::IcePropulsionSystemHandlerNode);
