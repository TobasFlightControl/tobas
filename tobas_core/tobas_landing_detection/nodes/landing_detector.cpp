// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <chrono>
#include <cmath>
#include <optional>

#include <rclcpp/duration.hpp>
#include <rclcpp/time.hpp>

#include <tobas_constants/ros_interface.hpp>
#include <tobas_dsp/low_pass_filter.hpp>
#include <tobas_kdl/tree_mass_holder.hpp>
#include <tobas_node/node.hpp>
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
bool held(std::optional<rclcpp::Time>& since, bool condition, const rclcpp::Time& stamp, const rclcpp::Duration& duration)
{
  if (!condition) {
    since.reset();
    return false;
  }
  if (!since) {
    since = stamp;
  }
  return stamp - *since >= duration;
}
}  // namespace

class LandingDetectorNode : public BaseNode
{
  using self = LandingDetectorNode;
  using super = BaseNode;

  static constexpr auto kPublishPeriod = 1s;

public:
  explicit LandingDetectorNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());

private:
  enum class State
  {
    kUnknown,
    kAirborne,
    kLandingSuspect,
    kLanded,
  } state_ = State::kUnknown;

  std::optional<double> weight_, min_thrust_sum_;
  dsp::LowPassFilter<double> force_z_lpf_, atti_rate_lpf_;
  std::optional<rclcpp::Time> last_force_time_, last_odom_time_;
  std::optional<rclcpp::Time> takeoff_since_, landing_since_;

  ros2::PublisherPtr<tobas_msgs::msg::LandedState> landed_pub_;
  ros2::SubscriberPtr<kdl::Tree> tree_sub_;
  ros2::SubscriberPtr<Drone> drone_sub_;
  ros2::SubscriberPtr<tobas_kdl_msgs::WrenchStamped> dist_force_sub_;
  ros2::SubscriberPtr<tobas_msgs::OdometryWithCovarianceStamped> odom_sub_;
  ros2::TimerPtr publish_timer_;

  void publishCurrentLandedState();
  void changeState(State state);

  void treeCb(const kdl::Tree::ConstSharedPtr& tree);
  void droneCb(const Drone::ConstSharedPtr& drone);
  void disturbanceForceCb(const tobas_kdl_msgs::WrenchStamped::ConstSharedPtr& dist_force);
  void odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& odom);
};

LandingDetectorNode::LandingDetectorNode(const rclcpp::NodeOptions& options)
  : super("landing_detector", nodeOptions_Default(options))
{
  constexpr double kLpfCutoff = 2.0;  // [Hz]
  force_z_lpf_.setCutoffFrequency(kLpfCutoff);
  atti_rate_lpf_.setCutoffFrequency(kLpfCutoff);

  landed_pub_ = createPublisher<tobas_msgs::msg::LandedState>(topic::kLanded);
  tree_sub_ = createSubscriber(topic::kKdlTree, &self::treeCb, this, true, true);
  drone_sub_ = createSubscriber(topic::kDrone, &self::droneCb, this, true, true);
  dist_force_sub_ = createSubscriber(topic::kDisturbanceForce, &self::disturbanceForceCb, this);
  odom_sub_ = createSubscriber(topic::kOdometry, &self::odomCb, this);
  publish_timer_ = createTimer(kPublishPeriod, &self::publishCurrentLandedState, this, false);
}

void LandingDetectorNode::publishCurrentLandedState()
{
  auto msg = std::make_unique<tobas_msgs::msg::LandedState>();
  msg->header.stamp = *last_odom_time_;
  msg->landed = state_ == State::kLanded;
  landed_pub_->publish(std::move(msg));
}

void LandingDetectorNode::changeState(State state)
{
  takeoff_since_.reset();
  landing_since_.reset();
  state_ = state;

  // Jazzy exposes only confirmed landing and flight. Suspected contact still counts as flight.
  if (state == State::kLanded) {
    TOBAS_INFO("Landing detected.");
  }
  else if (state == State::kAirborne) {
    TOBAS_INFO("Airborne.");
  }
  publishCurrentLandedState();
  publish_timer_->reset();
}

void LandingDetectorNode::treeCb(const kdl::Tree::ConstSharedPtr& tree)
{
  weight_ = kdl::TreeMassHolder(*tree).getMass() * st::kGravity;
}

void LandingDetectorNode::droneCb(const Drone::ConstSharedPtr& drone)
{
  double sum = 0.0;
  for (const auto& [link_name, rotor] : drone->prop->rotors) {
    sum += drone->prop->minThrust(link_name);
  }
  min_thrust_sum_ = sum;
}

void LandingDetectorNode::disturbanceForceCb(const tobas_kdl_msgs::WrenchStamped::ConstSharedPtr& dist_force)
{
  const rclcpp::Time stamp(dist_force->header.stamp);
  const auto force_z = dist_force->wrench.force.z();
  if (last_force_time_) {
    force_z_lpf_.update(force_z, (stamp - *last_force_time_).seconds());
  }
  else {
    force_z_lpf_.setValue(force_z);
  }
  last_force_time_ = stamp;
}

void LandingDetectorNode::odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& odom)
{
  if (!weight_ || !min_thrust_sum_ || !last_force_time_) {
    return;
  }

  const rclcpp::Time stamp(odom->header.stamp);
  const auto& motion = odom->odom.odom;

  // Filter the magnitude so opposite rates do not cancel when the vehicle rocks.
  const auto& gyro = motion.twist.rot;
  const auto atti_rate = std::hypot(gyro.x(), gyro.y());
  if (last_odom_time_) {
    atti_rate_lpf_.update(atti_rate, (stamp - *last_odom_time_).seconds());
  }
  else {
    atti_rate_lpf_.setValue(atti_rate);
  }
  last_odom_time_ = stamp;

  const auto vel = motion.frame.M * motion.twist.vel;
  const auto hor_speed = std::hypot(vel.x(), vel.y());
  const auto ver_speed = std::abs(vel.z());

  // At minimum rotor speed the ground supports only the remaining weight.
  const auto remaining_weight = *weight_ - *min_thrust_sum_;
  const auto reaction = force_z_lpf_.getValue() / remaining_weight;

  const auto airborne = reaction < 0.3;
  const auto contact = reaction > 0.7 && ver_speed < 0.3 && hor_speed < 0.5;
  const auto settled = contact && reaction > 0.9 && ver_speed < 0.2 && atti_rate_lpf_.getValue() < 10.0 * st::kDeg2Rad;

  constexpr auto kTakeoffTime = 200ms;
  constexpr auto kContactTime = 200ms;
  constexpr auto kSettledTime = 1s;
  switch (state_) {
    case State::kUnknown:
      if (held(takeoff_since_, airborne, stamp, kTakeoffTime)) {
        changeState(State::kAirborne);
      }
      else if (held(landing_since_, settled, stamp, kSettledTime)) {
        changeState(State::kLanded);
      }
      break;
    case State::kLanded:
      if (held(takeoff_since_, airborne, stamp, kTakeoffTime)) {
        changeState(State::kAirborne);
      }
      break;
    case State::kAirborne:
      if (held(landing_since_, contact, stamp, kContactTime)) {
        changeState(State::kLandingSuspect);
      }
      break;
    case State::kLandingSuspect:
      if (!contact) {
        changeState(State::kAirborne);
      }
      else if (held(landing_since_, settled, stamp, kSettledTime)) {
        changeState(State::kLanded);
      }
      break;
  }
}
}  // namespace tobas

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::LandingDetectorNode)
