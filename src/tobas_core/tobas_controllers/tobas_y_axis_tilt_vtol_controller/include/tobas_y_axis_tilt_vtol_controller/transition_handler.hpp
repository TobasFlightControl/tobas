#pragma once

#include <tobas_kdl/rotation.hpp>
#include <tobas_kdl/vector.hpp>
#include <tobas_std_tools/range.hpp>

#include <tobas_command_msgs/msg/vel_roll_side_slip_mode.hpp>
#include <tobas_debug_msgs/msg/vtol_controller_feedback.hpp>
#include <tobas_msgs/msg/fixed_wing_setpoint.hpp>

#include "tobas_y_axis_tilt_vtol_controller/backward_transition_trajectory.hpp"
#include "tobas_y_axis_tilt_vtol_controller/forward_transition_trajectory.hpp"
#include "tobas_y_axis_tilt_vtol_controller/translational_eom.hpp"

namespace tobas
{
namespace y_axis_tilt_vtol
{
class TransitionHandler
{
public:
  enum CommandType
  {
    MANUAL_MULTICOPTER,
    MANUAL_FIXED_WING,
    MULTICOPTER,
    FORWARD_FLIGHT,
    BACKWARD_TRANSITION,
  };

  explicit TransitionHandler(TranslationalEoM& _trans_eom);

  void updateCommandType(const CommandType& _command_type);
  void solve(
    const tobas_command_msgs::msg::VelRollSideSlipMode::UniquePtr& _cmd,
    const kdl::Vector& _cur_vel_G,
    const kdl::Rotation& _cur_rot,
    double& _roll,
    double& _pitch,
    double& _side_slip,
    double& _thrust,
    double& _thrust_angle);
  void fillFeedbackMsgs(
    tobas_msgs::msg::FixedWingSetpoint::UniquePtr& _fw_setpoint,
    tobas_debug_msgs::msg::VtolControllerFeedback::UniquePtr& _vtol_feedback);

  void setCruiseVelocity(const double& _cruise_velocity);   // [m/s]
  void setMinTransitionTime(const double& _time);           // [s]
  void setAoARange(const st::Range<double>& _alpha_limit);  // [rad]
  void setHorizontalNaturalFreq(const double& _freq);       // [rad/s]
  void setHorizontalDampingRatio(const double& _zeta);
  void setVerticalNatualFreq(const double& _freq);  // [rad/s]
  void setVerticalDampingRatio(const double& _zeta);

private:
  // mutables
  bool require_initialization_ = false;
  CommandType last_command_type_;
  ForwardTransitionTrajectory forward_transition_traj_;
  BackwardTransitionTrajectory backward_transition_traj_;
  double tar_vel_x_;
  double tar_vel_z_;
  double tar_acc_x_;
  double tar_acc_z_;
  kdl::Vector cur_vel_YW_;

  // Config
  TranslationalEoM& trans_eom_;
  double cruise_velocity_;
  double max_tilt_velocity_;
  double hor_wn_;
  double hor_zeta_;
  double ver_wn_;
  double ver_zeta_;

  void solveForwardFlight(
    const tobas_command_msgs::msg::VelRollSideSlipMode::UniquePtr& _cmd,
    const kdl::Vector& _cur_vel_G,
    const kdl::Rotation& _cur_rot,
    const double& _thrust_angle,
    double& _roll,
    double& _pitch,
    double& _side_slip,
    double& _thrust);
  void solveBackwardTransition(
    const tobas_command_msgs::msg::VelRollSideSlipMode::UniquePtr& _cmd,
    const kdl::Vector& _cur_vel_G,
    const kdl::Rotation& _cur_rot,
    const double& _thrust_angle,
    double& _roll,
    double& _pitch,
    double& _side_slip,
    double& _thrust);
  // calculate velocity viewed in yaw-rotated world frame
  static kdl::Vector calcVelYW(const kdl::Vector& _vel_G, const kdl::Rotation& _rot);
};
}  // namespace y_axis_tilt_vtol
}  // namespace tobas
