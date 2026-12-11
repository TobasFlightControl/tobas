// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <tobas_constants/ros.hpp>
#include <tobas_gazebo_common/constants.hpp>
#include <tobas_node/node.hpp>
#include <tobas_path_tools/join.hpp>
#include <tobas_ros2_tools/qos.hpp>

#include <tobas_drone_msgs_adapter/drone.hpp>
#include <tobas_msgs/msg/rotor_state_array.hpp>

namespace tobas::gazebo
{
class RotorStatesPublisherNode : public BaseNode
{
  using self = RotorStatesPublisherNode;
  using super = BaseNode;

public:
  explicit RotorStatesPublisherNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  Drone::ConstSharedPtr drone_;
  std::map<std::string, tobas_msgs::msg::RotorState> rotor_states_;

  ros2::PublisherPtr<tobas_msgs::msg::RotorStateArray> rotor_states_pub_;
  ros2::SubscriberPtr<Drone> drone_sub_;
  std::map<std::string, ros2::SubscriberPtr<tobas_msgs::msg::RotorState>> rotor_state_subs_;

  void droneCb(const Drone::ConstSharedPtr& _drone);
  void rotorStateCb(const tobas_msgs::msg::RotorState::ConstSharedPtr& _rotor_state);
};

RotorStatesPublisherNode::RotorStatesPublisherNode(const rclcpp::NodeOptions& _options)
  : super("gazebo_rotor_states_publisher", nodeOptions_Default(_options))
{
  rotor_states_pub_ = createPublisher<tobas_msgs::msg::RotorStateArray>(topic::kRotorStates);
  drone_sub_ = createSubscriber(topic::kDrone, &self::droneCb, this, ros2::qos::RetainedStateQoS());
}

void RotorStatesPublisherNode::droneCb(const Drone::ConstSharedPtr& _drone)
{
  if (!_drone->prop) {
    return;
  }

  rotor_states_.clear();
  rotor_state_subs_.clear();

  for (const auto& [link_name, _] : _drone->prop->rotors) {
    const auto topic = path::join(gazebo::kRotorStateTopicNS, link_name);
    rotor_state_subs_[link_name] = createSubscriber(topic, &self::rotorStateCb, this);
  }

  drone_ = _drone;
}

void RotorStatesPublisherNode::rotorStateCb(const tobas_msgs::msg::RotorState::ConstSharedPtr& _rotor_state)
{
  const auto& link_name = _rotor_state->link_name;

  if (rotor_states_.contains(link_name)) {
    TOBAS_WARN("Rotor '", link_name, "' is already updated.");
    return;
  }

  // Store rotor state.
  rotor_states_[link_name] = *_rotor_state;

  if (rotor_states_.size() == drone_->prop->numRotors()) {
    // Publish rotor states.
    auto rotor_states_msg = std::make_unique<tobas_msgs::msg::RotorStateArray>();
    rotor_states_msg->header.stamp = now();
    for (const auto& [_, state] : rotor_states_) {
      rotor_states_msg->states.push_back(state);
    }
    rotor_states_pub_->publish(std::move(rotor_states_msg));

    // Reset.
    rotor_states_.clear();
  }
}
}  // namespace tobas::gazebo

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::gazebo::RotorStatesPublisherNode)
