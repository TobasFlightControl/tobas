// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <magic_enum/magic_enum.hpp>

#include <tobas_constants/rc_command.hpp>
#include <tobas_constants/ros.hpp>
#include <tobas_constants/time.hpp>
#include <tobas_node/node.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_ros2_tools/time.hpp>

#include <tobas_msgs/msg/arming.hpp>
#include <tobas_msgs/msg/landed_state.hpp>
#include <tobas_msgs/msg/vehicle_health.hpp>
#include <tobas_msgs/srv/set_arm.hpp>
#include <tobas_msgs_adapter/odometry_stamped.hpp>
#include <tobas_msgs_adapter/odometry_with_covariance_stamped.hpp>
#include <tobas_msgs_adapter/rc_input.hpp>

#include "tobas_rc_teleop/accel_angle.hpp"
#include "tobas_rc_teleop/accel_pitch_yaw.hpp"
#include "tobas_rc_teleop/accel_rate.hpp"
#include "tobas_rc_teleop/accel_yaw.hpp"
#include "tobas_rc_teleop/aile_elev_rud_throttle.hpp"
#include "tobas_rc_teleop/angle_side_slip_throttle_vector.hpp"
#include "tobas_rc_teleop/angle_throttle.hpp"
#include "tobas_rc_teleop/angle_throttle_vector.hpp"
#include "tobas_rc_teleop/pos_vel_acc_angle.hpp"
#include "tobas_rc_teleop/pos_vel_acc_pitch_yaw.hpp"
#include "tobas_rc_teleop/pos_vel_acc_pitch_yaw_roll_side_slip_mode.hpp"
#include "tobas_rc_teleop/pos_vel_acc_yaw.hpp"
#include "tobas_rc_teleop/rate_throttle.hpp"
#include "tobas_rc_teleop/rate_throttle_vector.hpp"
#include "tobas_rc_teleop/speed_roll_dpitch.hpp"

namespace tobas::rc
{
class RCTeleopNode : public BaseNode
{
  using self = RCTeleopNode;
  using super = BaseNode;

  static constexpr double kArmCommandInfoPeriod = 2.0;  ///< [s]
  static constexpr double kWarnPeriod = 1.0;            ///< [s]

public:
  explicit RCTeleopNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  enum Stage
  {
    // Pre-Arm
    kCheckPrerequisites,
    kWaitForArming,

    // Post-Arm
    kWaitForEnable,
    kRunning,
  } stage_ = kCheckPrerequisites;

  const std::map<FlightMode, const char*> mode2str_{
    { FlightMode::kAcrobat, "Acrobat" },
    { FlightMode::kStabilize, "Stabilize" },
    { FlightMode::kLoiter, "Loiter" },
  };

  // Static parameters
  std::map<FlightMode, RcCommand> modes_;
  double arm_duration_, disarm_duration_;  ///< [s]

  // Dynamic parameters
  double arm_throt_thresh_;
  double arm_throt_hyst_;  ///< Hysteresis to prevent chattering

  // Mutables
  FlightMode cur_mode_;
  bool is_zero_throt_ = true;
  builtin_interfaces::msg::Time t_arm_start_, t_disarm_start_;
  tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr odom_;
  tobas_msgs::OdometryStamped::ConstSharedPtr setpoint_;
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;
  tobas_msgs::msg::VehicleHealth::ConstSharedPtr health_;
  tobas_msgs::msg::LandedState::ConstSharedPtr landed_;

  // Controllers
  std::map<FlightMode, std::unique_ptr<BaseController>> controllers_;

  // PubSub
  ros2::SubscriberPtr<tobas_msgs::OdometryWithCovarianceStamped> odom_sub_;
  ros2::SubscriberPtr<tobas_msgs::OdometryStamped> setpoint_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Arming> arming_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::VehicleHealth> health_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::LandedState> landed_sub_;
  ros2::SubscriberPtr<tobas_msgs::RCInput> rcin_sub_;

  // Service
  ros2::ServiceClientPtr<tobas_msgs::srv::SetArm> set_arm_sc_;

  void getStaticRosParams();
  void defineDynamicRosParams();
  void initializeControllers();
  void requestArmingRotors(bool _arming);
  void updateWithIdleCommand(const tobas_msgs::RCInput& _rcin);
  void resetCurrentController(const tobas_msgs::RCInput& _rcin);
  bool isFlightModeApplicable(FlightMode _mode);
  bool isLanded() const;

  void deadbandCb(double _p);
  void armThrottleThresholdCb(double _p);
  void armThrottleHysteresisCb(double _p);

  void odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom);
  void setpointCb(const tobas_msgs::OdometryStamped::ConstSharedPtr& _setpoint);
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
  void healthCb(const tobas_msgs::msg::VehicleHealth::ConstSharedPtr& _health);
  void landedCb(const tobas_msgs::msg::LandedState::ConstSharedPtr& _landed);
  void rcInputCb(const tobas_msgs::RCInput::ConstSharedPtr& _rcin);
};

RCTeleopNode::RCTeleopNode(const rclcpp::NodeOptions& _options) : super(node::kRcTeleop, nodeOptions_DParam(_options))
{
  TOBAS_ASSERT(mode2str_.size() == magic_enum::enum_count<FlightMode>());

  getStaticRosParams();
  initializeControllers();
  defineDynamicRosParams();

  odom_sub_ = createSubscriber(topic::kOdometry, &self::odomCb, this);
  setpoint_sub_ = createSubscriber(topic::kTrajSetpoint, &self::setpointCb, this);
  arming_sub_ = createSubscriber(topic::kArming, &self::armingCb, this);
  health_sub_ = createSubscriber(topic::kVehicleHealth, &self::healthCb, this);
  rcin_sub_ = createSubscriber(topic::kRcInput, &self::rcInputCb, this);
  landed_sub_ = createSubscriber(topic::kLanded, &self::landedCb, this, ros2::qos::LatchedStateQoS());

  set_arm_sc_ = create_client<tobas_msgs::srv::SetArm>(service::kSetArm);
}

void RCTeleopNode::getStaticRosParams()
{
  for (const auto mode : magic_enum::enum_values<FlightMode>()) {
    modes_[mode];
  }

  TOBAS_ASSERT(enumFromText(getStringParam("acrobat_mode"), modes_.at(FlightMode::kAcrobat)));
  TOBAS_ASSERT(enumFromText(getStringParam("stabilize_mode"), modes_.at(FlightMode::kStabilize)));
  TOBAS_ASSERT(enumFromText(getStringParam("loiter_mode"), modes_.at(FlightMode::kLoiter)));

  arm_duration_ = getDoubleParam("arm_duration");
  disarm_duration_ = getDoubleParam("disarm_duration");
}

void RCTeleopNode::defineDynamicRosParams()
{
  addDynamicDoubleParam("common/deadband", &self::deadbandCb, this, 1.0, 2, 0, 10, " %");
  addDynamicDoubleParam("common/arm_throttle_threshold", &self::armThrottleThresholdCb, this, 0.5, 2, 1, 6, " %");
  addDynamicDoubleParam("common/arm_throttle_hysteresis", &self::armThrottleHysteresisCb, this, 0.5, 2, 1, 6, " %");
}

void RCTeleopNode::initializeControllers()
{
  // Set the controller for each flight mode.
  for (const auto& [mode, cmd] : modes_) {
    switch (cmd) {
      case RcCommand::kRateThrottle:
        controllers_[mode] = std::make_unique<RateThrottleController>();
        break;
      case RcCommand::kRateThrottleVector:
        controllers_[mode] = std::make_unique<RateThrottleVectorController>();
        break;
      case RcCommand::kAngleThrottle:
        controllers_[mode] = std::make_unique<AngleThrottleController>();
        break;
      case RcCommand::kAngleThrottleVector:
        controllers_[mode] = std::make_unique<AngleThrottleVectorController>();
        break;
      case RcCommand::kAccelYaw:
        controllers_[mode] = std::make_unique<AccelYawController>();
        break;
      case RcCommand::kAccelPitchYaw:
        controllers_[mode] = std::make_unique<AccelPitchYawController>();
        break;
      case RcCommand::kPosVelAccYaw:
        controllers_[mode] = std::make_unique<PosVelAccYawController>();
        break;
      case RcCommand::kPosVelAccPitchYaw:
        controllers_[mode] = std::make_unique<PosVelAccPitchYawController>();
        break;
      case RcCommand::kAccelRate:
        controllers_[mode] = std::make_unique<AccelRateController>();
        break;
      case RcCommand::kAccelAngle:
        controllers_[mode] = std::make_unique<AccelAngleController>();
        break;
      case RcCommand::kPosVelAccAngle:
        controllers_[mode] = std::make_unique<PosVelAccAngleController>();
        break;
      case RcCommand::kSpeedRollDPitch:
        controllers_[mode] = std::make_unique<SpeedRollDeltaPitchController>();
        break;
      case RcCommand::kAileElevRudThrottle:
        controllers_[mode] = std::make_unique<AileElevRudThrottleController>();
        break;
      case RcCommand::kAngleSideSlipThrottleVector:
        controllers_[mode] = std::make_unique<AngleSideSlipThrottleVectorController>();
        break;
      case RcCommand::kPosVelAccPitchYawRollSideSlipMode:
        controllers_[mode] = std::make_unique<PosVelAccPitchYawRollSideSlipModeController>();
        break;
      default:
        TOBAS_EXIT("Invalid flight mode: ", static_cast<int>(mode));
    }

    controllers_.at(mode)->initialize(this, mode);
  }
}

void RCTeleopNode::requestArmingRotors(bool _arming)
{
  if (!set_arm_sc_->service_is_ready()) {
    TOBAS_ERROR("'", service::kSetArm, "' is not ready.");
    return;
  }

  const auto req = std::make_shared<tobas_msgs::srv::SetArm::Request>();
  req->arming = _arming;
  set_arm_sc_->async_send_request(req);
}

void RCTeleopNode::updateWithIdleCommand(const tobas_msgs::RCInput& _rcin)
{
  auto idle_rcin = _rcin;

  idle_rcin.roll = kRCInputMid;
  idle_rcin.pitch = kRCInputMid;
  idle_rcin.yaw = kRCInputMid;
  idle_rcin.throttle = kRcInputMin;

  controllers_.at(cur_mode_)->update(idle_rcin, odom_->odom.odom, isLanded());
}

void RCTeleopNode::resetCurrentController(const tobas_msgs::RCInput& _rcin)
{
  auto init_setpoint = odom_->odom.odom;

  // Use the setpoint as the initial target value if it exists.
  if (setpoint_) {
    const auto& sp = setpoint_->odom;
    if (sp.frame.p.isFinite()) {
      init_setpoint.frame.p = sp.frame.p;
    }
    if (sp.frame.M.isFinite()) {
      init_setpoint.frame.M = sp.frame.M;
    }
    if (sp.twist.vel.isFinite()) {
      init_setpoint.twist.vel = sp.twist.vel;
    }
    if (sp.twist.rot.isFinite()) {
      init_setpoint.twist.rot = sp.twist.rot;
    }
    if (sp.accel.linear.isFinite()) {
      init_setpoint.accel.linear = sp.accel.linear;
    }
    if (sp.accel.angular.isFinite()) {
      init_setpoint.accel.angular = sp.accel.angular;
    }
  }

  controllers_.at(_rcin.mode)->reset(_rcin.header.stamp, init_setpoint, isLanded());
}

bool RCTeleopNode::isFlightModeApplicable(FlightMode _mode)
{
  const auto& controller = controllers_.at(_mode);

  if (controller->requireHorizontalPosition()) {
    switch (health_->horizontal_position_accuracy) {
      case tobas_msgs::msg::VehicleHealth::PASSED:
        break;
      case tobas_msgs::msg::VehicleHealth::FAILED:
        TOBAS_WARN_THROTTLE(
          kWarnPeriod,
          mode2str_.at(_mode),
          " mode cannot be applied because the horizontal position estimation is inaccurate.");
        return false;
      case tobas_msgs::msg::VehicleHealth::IGNORED:
      case tobas_msgs::msg::VehicleHealth::UNKNOWN:
        TOBAS_WARN_THROTTLE(
          kWarnPeriod,
          mode2str_.at(_mode),
          " mode cannot be applied because the horizontal position estimation accuracy has not been checked.");
        return false;
      default:
        TOBAS_ERROR(
          "The horizontal position accuracy state is invalid: ",
          static_cast<int>(health_->horizontal_position_accuracy));
        return false;
    }
  }

  if (controller->requireVerticalPosition()) {
    switch (health_->vertical_position_accuracy) {
      case tobas_msgs::msg::VehicleHealth::PASSED:
        break;
      case tobas_msgs::msg::VehicleHealth::FAILED:
        TOBAS_WARN_THROTTLE(
          kWarnPeriod,
          mode2str_.at(_mode),
          " mode cannot be applied because the vertical position estimation is inaccurate.");
        return false;
      case tobas_msgs::msg::VehicleHealth::IGNORED:
      case tobas_msgs::msg::VehicleHealth::UNKNOWN:
        TOBAS_WARN_THROTTLE(
          kWarnPeriod,
          mode2str_.at(_mode),
          " mode cannot be applied because the vertical position estimation accuracy has not been checked.");
        return false;
      default:
        TOBAS_ERROR(
          "The vertical position accuracy state is invalid: ", static_cast<int>(health_->vertical_position_accuracy));
        return false;
    }
  }

  if (controller->requireAttitude()) {
    switch (health_->attitude_accuracy) {
      case tobas_msgs::msg::VehicleHealth::PASSED:
        break;
      case tobas_msgs::msg::VehicleHealth::FAILED:
        TOBAS_WARN_THROTTLE(
          kWarnPeriod, mode2str_.at(_mode), " mode cannot be applied because the attitude estimation is inaccurate.");
        return false;
      case tobas_msgs::msg::VehicleHealth::IGNORED:
      case tobas_msgs::msg::VehicleHealth::UNKNOWN:
        TOBAS_WARN_THROTTLE(
          kWarnPeriod,
          mode2str_.at(_mode),
          " mode cannot be applied because the attitude estimation accuracy has not been checked.");
        return false;
      default:
        TOBAS_ERROR("The attitude accuracy state is invalid: ", static_cast<int>(health_->attitude_accuracy));
        return false;
    }
  }

  if (controller->requireHeading()) {
    switch (health_->heading_accuracy) {
      case tobas_msgs::msg::VehicleHealth::PASSED:
        break;
      case tobas_msgs::msg::VehicleHealth::FAILED:
        TOBAS_WARN_THROTTLE(
          kWarnPeriod, mode2str_.at(_mode), " mode cannot be applied because the heading estimation is inaccurate.");
        return false;
      case tobas_msgs::msg::VehicleHealth::IGNORED:
      case tobas_msgs::msg::VehicleHealth::UNKNOWN:
        TOBAS_WARN_THROTTLE(
          kWarnPeriod,
          mode2str_.at(_mode),
          " mode cannot be applied because the heading estimation accuracy has not been checked.");
        return false;
      default:
        TOBAS_ERROR("The heading accuracy state is invalid: ", static_cast<int>(health_->heading_accuracy));
        return false;
    }
  }

  return true;
}

bool RCTeleopNode::isLanded() const
{
  return landed_ && landed_->state == tobas_msgs::msg::LandedState::LANDED;
}

void RCTeleopNode::deadbandCb(double _p)
{
  for (const auto& [_, controller] : controllers_) {
    controller->setDeadband(_p / 100.0);
  }
}

void RCTeleopNode::armThrottleThresholdCb(double _p)
{
  arm_throt_thresh_ = kRcInputRange * (_p / 100.0);
}

void RCTeleopNode::armThrottleHysteresisCb(double _p)
{
  arm_throt_hyst_ = kRcInputRange * (_p / 100.0);
}

void RCTeleopNode::odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom)
{
  odom_ = _odom;
}

void RCTeleopNode::setpointCb(const tobas_msgs::OdometryStamped::ConstSharedPtr& _setpoint)
{
  setpoint_ = _setpoint;
}

void RCTeleopNode::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  arming_ = _arming;

  if (!_arming->data) {
    setpoint_.reset();
  }
}

void RCTeleopNode::healthCb(const tobas_msgs::msg::VehicleHealth::ConstSharedPtr& _health)
{
  health_ = _health;

  // If the link is lost, reset the stage so commands from before the loss do not remain active.
  if (_health->radio_link == tobas_msgs::msg::VehicleHealth::FAILED) {
    if (stage_ != kCheckPrerequisites) {
      stage_ = kCheckPrerequisites;
      TOBAS_WARN("The radio control command has been reset because the link was lost.");
    }
  }
}

void RCTeleopNode::landedCb(const tobas_msgs::msg::LandedState::ConstSharedPtr& _landed)
{
  landed_ = _landed;
}

void RCTeleopNode::rcInputCb(const tobas_msgs::RCInput::ConstSharedPtr& _rcin)
{
  if (_rcin->status != tobas_msgs::msg::RCInput::STATUS_OK) {
    return;
  }

  switch (stage_) {
    case kCheckPrerequisites: {
      if (!odom_) {
        TOBAS_WARN_THROTTLE(kTypicalWarnPeriod, "Waiting for odometry.");
        break;
      }
      if (!arming_) {
        TOBAS_WARN_THROTTLE(kTypicalWarnPeriod, "Waiting for arming status.");
        break;
      }
      if (!health_) {
        TOBAS_WARN_THROTTLE(kTypicalWarnPeriod, "Warting for vehicle health status.");
        break;
      }
      if (!landed_) {
        TOBAS_WARN_THROTTLE(kTypicalWarnPeriod, "Warting for landing status.");
        break;
      }

      t_arm_start_ = _rcin->header.stamp;
      stage_ = kWaitForArming;
      break;
    }

    case kWaitForArming: {
      // If already armed, move to the next stage.
      // Check the current arming state before checking the arm command so manual control can take over from program mode.
      if (arming_->data) {
        stage_ = kWaitForEnable;
        break;
      }

      // If the arm command is being input
      if (
        std::max(std::abs(_rcin->roll), std::abs(_rcin->pitch)) < arm_throt_thresh_ &&
        _rcin->yaw < kRcInputMin + arm_throt_thresh_ && _rcin->throttle < kRcInputMin + arm_throt_thresh_) {
        // Request arming once if the arm command has been held for a fixed time.
        if ((_rcin->header.stamp - t_arm_start_).seconds() > arm_duration_) {
          TOBAS_INFO("Arming rotors...");
          requestArmingRotors(true);
          t_arm_start_ = _rcin->header.stamp;
          break;
        }

        // Continue without resetting the time only when arming is possible.
        if (!_rcin->enable) {
          TOBAS_WARN_THROTTLE(kWarnPeriod, "Please turn on the enable switch before arming.");
          t_arm_start_ = _rcin->header.stamp;
          break;
        }

        if (_rcin->kill) {
          TOBAS_WARN_THROTTLE(kWarnPeriod, "Please turn off the kill switch before arming.");
          t_arm_start_ = _rcin->header.stamp;
          break;
        }

        if (!health_->ok) {
          TOBAS_WARN_THROTTLE(kWarnPeriod, "Cannot arm because pre-arm check failed.");
          t_arm_start_ = _rcin->header.stamp;
          break;
        }

        if (!isFlightModeApplicable(_rcin->mode)) {
          t_arm_start_ = _rcin->header.stamp;
          break;
        }

        TOBAS_INFO_THROTTLE(kArmCommandInfoPeriod, "Arm stick position detected. Hold to arm.");
        break;
      }
      else {
        t_arm_start_ = _rcin->header.stamp;
        break;
      }
    }

    case kWaitForEnable: {
      // Reset the stage if disarmed.
      if (!arming_->data) {
        t_arm_start_ = _rcin->header.stamp;
        stage_ = kCheckPrerequisites;
        break;
      }

      // Move to the next stage if RC input is enabled.
      if (_rcin->enable) {
        // Do not transition while the kill switch is on, to avoid disarming immediately after entering manual mode.
        if (_rcin->kill) {
          TOBAS_WARN_THROTTLE(kWarnPeriod, "Turn off the kill switch before enabling RC control.");
          break;
        }

        // Check that the flight mode is applicable.
        if (!isFlightModeApplicable(_rcin->mode)) {
          break;
        }

        resetCurrentController(*_rcin);
        cur_mode_ = _rcin->mode;
        TOBAS_INFO("First flight mode has been set to '", mode2str_.at(_rcin->mode), "'.");

        t_disarm_start_ = _rcin->header.stamp;
        stage_ = kRunning;
      }

      break;
    }

    case kRunning: {
      // Reset the stage if disarmed.
      if (!arming_->data) {
        t_arm_start_ = _rcin->header.stamp;
        stage_ = kCheckPrerequisites;
        break;
      }

      // Immediately disarm if the kill switch is on.
      if (_rcin->kill) {
        TOBAS_WARN_THROTTLE(kWarnPeriod, "The kill switch has been activated. Forcing disarm.");
        requestArmingRotors(false);
        break;
      }

      // Return to standby mode if the enable switch is off.
      if (!_rcin->enable) {
        TOBAS_INFO("RC control is disabled.");
        stage_ = kWaitForEnable;
        break;
      }

      // If the flight mode changes, apply the change only when the new mode is applicable.
      // Otherwise, keep the previous flight mode.
      if (_rcin->mode != cur_mode_ && isFlightModeApplicable(_rcin->mode)) {
        resetCurrentController(*_rcin);
        cur_mode_ = _rcin->mode;
        TOBAS_INFO("Flight mode changed to '", mode2str_.at(_rcin->mode), "'.");
      }

      const auto zero_throt_thresh =
        kRcInputMin + arm_throt_thresh_ + static_cast<int>(is_zero_throt_) * arm_throt_hyst_;
      if (isLanded() && _rcin->throttle < zero_throt_thresh) {  // Zero throttle on the ground
        is_zero_throt_ = true;

        // Send an idle command for safety.
        updateWithIdleCommand(*_rcin);

        // If this is also the disarm command
        if (
          std::max(std::abs(_rcin->roll), std::abs(_rcin->pitch)) < arm_throt_thresh_ &&
          _rcin->yaw > kRcInputMax - arm_throt_thresh_) {
          TOBAS_INFO_THROTTLE(kArmCommandInfoPeriod, "Disarm stick position detected. Hold to disarm.");
          if ((_rcin->header.stamp - t_disarm_start_).seconds() > disarm_duration_) {  // Request if held long enough.
            TOBAS_INFO("Disarming rotors...");
            requestArmingRotors(false);
            t_disarm_start_ = _rcin->header.stamp;
          }
          break;  // Exit without updating the disarm command start time.
        }
      }
      else {  // Otherwise, send the command normally.
        is_zero_throt_ = false;
        controllers_.at(cur_mode_)->update(*_rcin, odom_->odom.odom, isLanded());
      }

      // Update the disarm command start time before exiting.
      t_disarm_start_ = _rcin->header.stamp;
      break;
    }

    default: {
      TOBAS_ERROR("Invalid stage: ", static_cast<int>(stage_));
      break;
    }
  }
}
}  // namespace tobas::rc

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::rc::RCTeleopNode)
