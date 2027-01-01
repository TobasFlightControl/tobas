// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <tobas_trajectory_generation/online/velocity_limited.hpp>

#include <tobas_command_msgs_adapter/accel.hpp>
#include <tobas_command_msgs_adapter/angle.hpp>

#include "./base_controller.hpp"

namespace tobas::rc
{
class AccelAngleController : public BaseController
{
  using self = AccelAngleController;

public:
  explicit AccelAngleController();

  bool requireHorizontalPosition() const override;
  bool requireVerticalPosition() const override;
  bool requireAttitude() const override;
  bool requireHeading() const override;

  void initialize(BaseNode* _node, FlightMode _mode) override;
  void reset(const builtin_interfaces::msg::Time& _stamp, const tobas_msgs::Odometry& _setpoint, bool _landed) override;
  void update(const tobas_msgs::RCInput& _rcin, const tobas_msgs::Odometry& _odom, bool _landed) override;

private:
  rclcpp::Time t_last_rcin_;
  traj::VelocityLimitedOnlineTrajectoryGenerator ax_filt_, ay_filt_, roll_filt_, pitch_filt_;
  double tar_yaw_;

  // ROS parameters
  double max_hor_acc_;       ///< [m/s^2]
  double max_ver_acc_up_;    ///< [m/s^2]
  double max_ver_acc_down_;  ///< [m/s^2]
  double max_attitude_;      ///< [rad]
  double max_head_rate_;     ///< [rad/s]
  double hor_acc_expo_;
  double ver_acc_expo_;
  double atti_expo_;
  double head_expo_;

  // Publisher
  ros2::PublisherPtr<tobas_command_msgs::Accel> accel_pub_;
  ros2::PublisherPtr<tobas_command_msgs::Angle> angle_pub_;

  void publishAccel(const builtin_interfaces::msg::Time& _stamp, const kdl::Vector& _acc);
  void publishAngle(const builtin_interfaces::msg::Time& _stamp, double _roll, double _pitch, double _yaw);

  void maxHorizontalAccelCb(double _p);
  void maxHorizontalJerkCb(double _p);
  void maxVerticalAccelUpCb(double _p);
  void maxVerticalAccelDownCb(double _p);
  void maxAttitudeCb(double _p);
  void maxAttitudeRateCb(double _p);
  void maxHeadingRateCb(double _p);
  void horizontalAccelExpoCb(double _p);
  void verticalAccelExpoCb(double _p);
  void attitudeExpoCb(double _p);
  void headingExpoCb(double _p);
};
}  // namespace tobas::rc
