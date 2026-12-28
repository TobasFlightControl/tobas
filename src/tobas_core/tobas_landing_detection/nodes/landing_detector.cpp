// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <chrono>
#include <cmath>
#include <optional>

#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>

#include <tobas_constants/ros.hpp>
#include <tobas_dsp/low_pass_filter.hpp>
#include <tobas_kdl/tree_mass_holder.hpp>
#include <tobas_node/node.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_std_tools/universal_constants.hpp>

#include <tobas_drone_msgs_adapter/drone.hpp>
#include <tobas_kdl_msgs_adapter/tree.hpp>
#include <tobas_kdl_msgs_adapter/wrench_stamped.hpp>
#include <tobas_msgs/msg/landed_state.hpp>
#include <tobas_msgs_adapter/odometry_with_covariance_stamped.hpp>

using namespace std::chrono_literals;

namespace tobas
{
namespace
{
/**
 * Return true once the condition has held continuously for at least `_duration`.
 * Record the first true sample's timestamp in `_since` and clear it whenever the condition is false.
 */
bool held(
  std::optional<rclcpp::Time>& _since,
  bool _condition,
  const rclcpp::Time& cur_time,
  const rclcpp::Duration& _duration)
{
  if (!_condition) {
    _since.reset();
    return false;
  }
  if (!_since) {
    _since = cur_time;
  }
  return cur_time - *_since >= _duration;
}

const char* stateName(uint8_t _state)
{
  switch (_state) {
    case tobas_msgs::msg::LandedState::UNKNOWN:
      return "UNKNOWN";
    case tobas_msgs::msg::LandedState::AIRBORNE:
      return "AIRBORNE";
    case tobas_msgs::msg::LandedState::LANDING_SUSPECT:
      return "LANDING_SUSPECT";
    case tobas_msgs::msg::LandedState::LANDED:
      return "LANDED";
    default:
      return "INVALID";
  }
}
}  // namespace

class LandingDetectorNode : public BaseNode
{
  using self = LandingDetectorNode;
  using super = BaseNode;

public:
  explicit LandingDetectorNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  std::optional<double> weight_;          // [N]
  std::optional<double> min_thrust_sum_;  // [N]

  tobas_msgs::msg::LandedState landed_;
  dsp::LowPassFilter<double> ver_force_lpf_, atti_rate_lpf_;
  std::optional<rclcpp::Time> last_force_time_, last_odom_time_;
  std::optional<rclcpp::Time> takeoff_since_, landing_since_;

  ros2::PublisherPtr<tobas_msgs::msg::LandedState> landed_pub_;
  ros2::SubscriberPtr<kdl::Tree> tree_sub_;
  ros2::SubscriberPtr<Drone> drone_sub_;
  ros2::SubscriberPtr<tobas_msgs::OdometryWithCovarianceStamped> odom_sub_;
  ros2::SubscriberPtr<tobas_kdl_msgs::WrenchStamped> force_sub_;
  ros2::TimerPtr publish_timer_;

  void transition(uint8_t _state);

  void treeCb(const kdl::Tree::ConstSharedPtr& _tree);
  void droneCb(const Drone::ConstSharedPtr& _drone);
  void forceCb(const tobas_kdl_msgs::WrenchStamped::ConstSharedPtr& _force);
  void odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom);

  void publishTimerCb();
};

LandingDetectorNode::LandingDetectorNode(const rclcpp::NodeOptions& _options)
  : super("landing_detector", nodeOptions_Default(_options))
{
  landed_.state = tobas_msgs::msg::LandedState::UNKNOWN;

  constexpr double kLpfCutoff = 2.0;  // [Hz]
  ver_force_lpf_.setCutoffFrequency(kLpfCutoff);
  atti_rate_lpf_.setCutoffFrequency(kLpfCutoff);

  landed_pub_ = createPublisher<tobas_msgs::msg::LandedState>(topic::kLanded);

  tree_sub_ = createSubscriber(topic::kKdlTree, &self::treeCb, this, ros2::qos::LatchedStateQoS());
  drone_sub_ = createSubscriber(topic::kDrone, &self::droneCb, this, ros2::qos::LatchedStateQoS());
  odom_sub_ = createSubscriber(topic::kOdometry, &self::odomCb, this);
  force_sub_ = createSubscriber(topic::kDisturbanceForce, &self::forceCb, this);

  publish_timer_ = createTimer(50ms, &self::publishTimerCb, this);
}

void LandingDetectorNode::transition(uint8_t _state)
{
  takeoff_since_.reset();
  landing_since_.reset();

  if (landed_.state == _state) {
    return;
  }

  TOBAS_INFO("Landing state changed from ", stateName(landed_.state), " to ", stateName(_state), ".");

  landed_.state = _state;
  landed_pub_->publish(landed_);
}

void LandingDetectorNode::treeCb(const kdl::Tree::ConstSharedPtr& _tree)
{
  weight_ = kdl::TreeMassHolder(*_tree).getMass() * st::kGravity;
}

void LandingDetectorNode::droneCb(const Drone::ConstSharedPtr& _drone)
{
  double min_thrust_sum = 0.0;
  for (const auto& [link_name, _] : _drone->prop->rotors) {
    min_thrust_sum += _drone->prop->minThrust(link_name);
  }
  min_thrust_sum_ = min_thrust_sum;
}

void LandingDetectorNode::forceCb(const tobas_kdl_msgs::WrenchStamped::ConstSharedPtr& _force)
{
  const auto ver_force = _force->wrench.force.z();
  const rclcpp::Time cur_time(_force->header.stamp);

  if (last_force_time_) {
    ver_force_lpf_.update(ver_force, (cur_time - *last_force_time_).seconds());
  }
  else {
    ver_force_lpf_.setValue(ver_force);
  }

  last_force_time_ = cur_time;
}

void LandingDetectorNode::odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom)
{
  if (!weight_ || !min_thrust_sum_ || !last_force_time_) {
    return;
  }

  const auto& odom = _odom->odom.odom;
  const rclcpp::Time cur_time(_odom->header.stamp);

  // Compute the magnitude of the roll and pitch rates before filtering
  // so that opposite rates do not cancel out when the vehicle rocks.
  // The filter attenuates brief gyro spikes.
  const auto& gyro_B = odom.twist.rot;
  const auto atti_rate = std::hypot(gyro_B.x(), gyro_B.y());  // [rad/s]
  if (last_odom_time_) {
    atti_rate_lpf_.update(atti_rate, (cur_time - *last_odom_time_).seconds());
  }
  else {
    atti_rate_lpf_.setValue(atti_rate);
  }

  last_odom_time_ = cur_time;
  landed_.header.stamp = cur_time;

  const auto& rot_WB = odom.frame.M;
  const auto vel_W = rot_WB * odom.twist.vel;
  const auto hor_speed = std::hypot(vel_W.x(), vel_W.y());  // [m/s]
  const auto ver_speed = std::abs(vel_W.z());               // [m/s]

  // A high minimum rotor speed can keep the ground reaction force below the landing threshold.
  // Normalize it by the vehicle weight minus the total minimum thrust.
  const auto remaining_weight = *weight_ - *min_thrust_sum_;           // [N]
  const auto reaction = ver_force_lpf_.getValue() / remaining_weight;  // [-]

  const auto airborne = reaction < 0.3;
  const auto contact = reaction > 0.7 && ver_speed < 0.3 && hor_speed < 0.5;
  const auto settled = contact && reaction > 0.9 && ver_speed < 0.2 && atti_rate_lpf_.getValue() < 10.0 * st::kDeg2Rad;

  constexpr auto kTakeoffTime = 200ms;
  constexpr auto kContactTime = 200ms;
  constexpr auto kSettledTime = 1s;
  switch (landed_.state) {
    case tobas_msgs::msg::LandedState::UNKNOWN:
      if (held(takeoff_since_, airborne, cur_time, kTakeoffTime)) {
        transition(tobas_msgs::msg::LandedState::AIRBORNE);
      }
      else if (held(landing_since_, settled, cur_time, kContactTime + kSettledTime)) {
        transition(tobas_msgs::msg::LandedState::LANDED);
      }
      break;
    case tobas_msgs::msg::LandedState::LANDED:
      if (held(takeoff_since_, airborne, cur_time, kTakeoffTime)) {
        transition(tobas_msgs::msg::LandedState::AIRBORNE);
      }
      break;
    case tobas_msgs::msg::LandedState::AIRBORNE:
      if (held(landing_since_, contact, cur_time, kContactTime)) {
        transition(tobas_msgs::msg::LandedState::LANDING_SUSPECT);
      }
      break;
    case tobas_msgs::msg::LandedState::LANDING_SUSPECT:
      if (!contact) {
        transition(tobas_msgs::msg::LandedState::AIRBORNE);
      }
      else if (held(landing_since_, settled, cur_time, kSettledTime)) {
        transition(tobas_msgs::msg::LandedState::LANDED);
      }
      break;
  }
}

void LandingDetectorNode::publishTimerCb()
{
  landed_pub_->publish(landed_);
}
}  // namespace tobas

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::LandingDetectorNode)
