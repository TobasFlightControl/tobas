// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <mutex>
#include <optional>
#include <ranges>
#include <span>
#include <vector>

#include <tobas_algorithm/core.hpp>
#include <tobas_constants/ros.hpp>
#include <tobas_geographic/geography.hpp>
#include <tobas_mission_items/mission.hpp>
#include <tobas_node/node.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_ros2_tools/sync_service_client.hpp>
#include <tobas_ros2_tools/time.hpp>
#include <tobas_std_tools/byte.hpp>
#include <tobas_trajectory_generation/offline/catmull_rom.hpp>
#include <tobas_trajectory_generation/offline/jerk_limited.hpp>
#include <tobas_trajectory_generation/offline/jerk_limited_velocity.hpp>
#include <tobas_trajectory_generation/offline/linear.hpp>

#include <tobas_command_msgs_adapter/angle.hpp>
#include <tobas_command_msgs_adapter/pos_vel_acc.hpp>
#include <tobas_command_msgs_adapter/pos_vel_acc_pitch_yaw.hpp>
#include <tobas_command_msgs_adapter/pos_vel_acc_yaw.hpp>
#include <tobas_mission_msgs/action/execute_mission.hpp>
#include <tobas_msgs/msg/arming.hpp>
#include <tobas_msgs/msg/geodetic_coordinates.hpp>
#include <tobas_msgs/msg/landed_state.hpp>
#include <tobas_msgs/msg/vehicle_health.hpp>
#include <tobas_msgs/srv/set_arm.hpp>
#include <tobas_msgs_adapter/odometry_stamped.hpp>
#include <tobas_msgs_adapter/odometry_with_covariance_stamped.hpp>
#include <tobas_msgs_adapter/rc_input.hpp>

using namespace std::chrono_literals;
using VH = tobas_msgs::msg::VehicleHealth;

namespace tobas::mission
{
namespace
{
using CatmullRomPath = traj::CatmullRomPath<Eigen::Vector3d>;

/** Return true when `value` is finite and positive. */
inline bool isPositive(double _value)
{
  return std::isfinite(_value) && _value > 0.0;
}

inline double selectConservativeLimit(double _current, double _candidate)
{
  if (!isPositive(_candidate)) {
    return _current;
  }
  return isPositive(_current) ? std::min(_current, _candidate) : _candidate;
}

struct PathComponentScale
{
  /**
   * Maximum horizontal and vertical component coefficients for path arc length `s`.
   * For example, `horizontal = 1` and `vertical = 0` is a horizontal-only path.
   * `horizontal = 0` and `vertical = 1` is a vertical-only path.
   * `horizontal` and `vertical` are separate norms, so their sum is not necessarily 1.
   */
  double horizontal = 0.0;
  double vertical = 0.0;
};

size_t selectPathConstraintSampleCount(const CatmullRomPath& _path)
{
  constexpr double kPathConstraintSampleInterval = 1.0;  // [m]
  constexpr size_t kPathConstraintSamplesPerSegment = 20;
  constexpr size_t kMaxPathConstraintSamples = 5000;

  // Increase the sample count by distance for long paths.
  // For short paths with many turns, increase it by segment count.
  const auto length_based_samples = static_cast<size_t>(std::ceil(_path.length() / kPathConstraintSampleInterval));
  const auto segment_based_samples = _path.segmentCount() * kPathConstraintSamplesPerSegment;
  return std::clamp(std::max(length_based_samples, segment_based_samples), 1UL, kMaxPathConstraintSamples);
}

PathComponentScale getMaxPathComponentScale(const CatmullRomPath& _path)
{
  PathComponentScale scale;
  const auto path_length = _path.length();
  const auto sample_count = selectPathConstraintSampleCount(_path);

  // In a Catmull-Rom curve, the tangent direction changes within each interval.
  // Sample the whole path and use the strictest component coefficients.
  for (size_t sample = 0; sample <= sample_count; ++sample) {
    const auto s = path_length * static_cast<double>(sample) / static_cast<double>(sample_count);
    const auto tangent = _path.get(s).tangent;
    scale.horizontal = std::max(scale.horizontal, std::hypot(tangent.x(), tangent.y()));
    scale.vertical = std::max(scale.vertical, std::abs(tangent.z()));
  }
  return scale;
}

double selectPathConstraintLimit(double _horizontal_limit, double _vertical_limit, const PathComponentScale& _scale)
{
  // Convert per-axis constraints into scalar constraints along path arc length `s`.
  // Since `v_xy = horizontal_scale * s_dot` and `v_z = vertical_scale * s_dot`,
  // divide each axis limit by the corresponding component coefficient.
  auto path_limit = std::numeric_limits<double>::infinity();
  if (_scale.horizontal > 0.0) {
    path_limit = std::min(path_limit, _horizontal_limit / _scale.horizontal);
  }
  if (_scale.vertical > 0.0) {
    path_limit = std::min(path_limit, _vertical_limit / _scale.vertical);
  }
  return std::isfinite(path_limit) ? path_limit : std::min(_horizontal_limit, _vertical_limit);
}
}  // namespace

class MulticopterMissionExecutorNode : public BaseNode
{
  using self = MulticopterMissionExecutorNode;
  using super = BaseNode;

  using Action = tobas_mission_msgs::action::ExecuteMission;
  using Goal = Action::Goal;
  using GoalPtr = Goal::ConstSharedPtr;
  using Result = Action::Result;
  using ResultPtr = Result::SharedPtr;
  using GoalHandle = rclcpp_action::ServerGoalHandle<Action>;
  using GoalHandlePtr = std::shared_ptr<GoalHandle>;

  static constexpr double kCommandRate = 100.0;      ///< [Hz]
  static constexpr double kAttitudeRate = M_PI / 6;  ///< [rad/s]

public:
  explicit MulticopterMissionExecutorNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  geo::Geography geography_;

  struct WaypointConfig
  {
    double max_hor_vel;    ///< [m/s]
    double max_hor_acc;    ///< [m/s^2]
    double max_hor_jerk;   ///< [m/s^3]
    double max_ver_vel;    ///< [m/s]
    double max_ver_acc;    ///< [m/s^2]
    double max_ver_jerk;   ///< [m/s^3]
    double max_head_rate;  ///< [rad/s]
    double max_head_acc;   ///< [rad/s^2]
  } wp_cfg_;
  struct TakeoffConfig
  {
    double max_speed;  ///< [m/s]
    double max_accel;  ///< [m/s^2]
    double max_jerk;   ///< [m/s^3]
  } takeoff_cfg_;
  struct LandConfig
  {
    double speed;  ///< [m/s]
  } land_cfg_;
  struct ReturnToLaunchConfig
  {
    double min_alt;  ///< [m]
  } rtl_cfg_;

  std::mutex execution_mutex_;
  bool is_executing_ = false;
  uint8_t mission_priority_ = tobas_mission_msgs::msg::Priority::NORMAL;
  std::optional<kdl::Vector> launch_point_;

  enum class Status
  {
    kNoProblem,
    kMissionSuperseded,
    kManualOverride,
  } status_ = Status::kNoProblem;

  enum class PathResult
  {
    kReached,
    kTimedOut,
    kInterrupted,
  };

  /** Target trajectory point expressed in the global frame. */
  struct Command
  {
    kdl::Vector pos;
    kdl::Vector vel;
    kdl::Vector acc;
    kdl::Euler rot;
  } command_;

  tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr odom_;
  tobas_msgs::OdometryStamped::ConstSharedPtr setpoint_;
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;
  tobas_msgs::msg::LandedState::ConstSharedPtr landed_;
  tobas_msgs::msg::VehicleHealth::ConstSharedPtr health_;
  tobas_msgs::msg::GeodeticCoordinates::ConstSharedPtr gnss_origin_;
  tobas_msgs::RCInput::ConstSharedPtr rcin_;

  ros2::PublisherPtr<tobas_command_msgs::Angle> angle_pub_;
  ros2::PublisherPtr<tobas_command_msgs::PosVelAcc> pva_pub_;
  ros2::PublisherPtr<tobas_command_msgs::PosVelAccYaw> pvay_pub_;
  ros2::PublisherPtr<tobas_command_msgs::PosVelAccPitchYaw> pvapy_pub_;

  ros2::SubscriberPtr<tobas_msgs::OdometryWithCovarianceStamped> odom_sub_;
  ros2::SubscriberPtr<tobas_msgs::OdometryStamped> setpoint_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Arming> arming_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::LandedState> landed_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::VehicleHealth> health_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::GeodeticCoordinates> gnss_origin_sub_;
  ros2::SubscriberPtr<tobas_msgs::RCInput> rcin_sub_;

  std::optional<ros2::SyncServiceClient<tobas_msgs::srv::SetArm>> set_arm_sc_;

  ros2::ActionServerPtr<Action> as_;

  void getStaticRosParams();
  bool isManualControlEnabled() const;

  /** Initialize the command from the setpoint if it exists, otherwise from the current state. */
  void initializeCommand();

  /** Publish the command. */
  void publishCommand(const rclcpp::Time& _stamp);

  /** Arm or disarm rotors synchronously. */
  bool armRotors(bool _arming);

  /** Smoothly stop from the current command. */
  void brake();

  /**
   * Handle shutdown appropriately in response to external requests.
   * This includes cancellation, supersession, and similar requests.
   *
   * @return bool Whether the mission can continue.
   */
  bool handleExternalRequest(const GoalHandlePtr& _gh, const ResultPtr& _res);

  /**
   * Verify the navigation states required by the current mission phase.
   *
   * Vertical position accuracy is always required because every mission phase,
   * including the emergency landing fallback, uses altitude control.
   * GNSS fix and horizontal position accuracy are checked only when requested.
   * If a requested horizontal navigation state is lost in flight,
   * land using the remaining navigation capabilities before aborting.
   *
   * @return bool Whether the mission can continue.
   */
  bool ensureNavigationHealth(
    bool _require_gnss_fix,
    bool _require_horizontal_position_accuracy,
    const char* _mission_name,
    const GoalHandlePtr& _gh,
    const ResultPtr& _res);

  void recoverWaypointTimeout(const GoalHandlePtr& _gh, const ResultPtr& _res);
  void landAfterTimeout(const char* _reason, const GoalHandlePtr& _gh, const ResultPtr& _res);

  PathResult executeWaypoints(std::span<const Waypoint> _goals, const GoalHandlePtr& _gh, const ResultPtr& _res);
  bool executeTakeoff(const Takeoff& _goal, const GoalHandlePtr& _gh, const ResultPtr& _res);
  bool executeLand(const Land& _goal, const GoalHandlePtr& _gh, const ResultPtr& _res);
  bool executeRTL(const ReturnToLaunch& _goal, const GoalHandlePtr& _gh, const ResultPtr& _res);

  void odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom);
  void setpointCb(const tobas_msgs::OdometryStamped::ConstSharedPtr& _setpoint);
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
  void landedCb(const tobas_msgs::msg::LandedState::ConstSharedPtr& _landed);
  void healthCb(const tobas_msgs::msg::VehicleHealth::ConstSharedPtr& _health);
  void gnssOriginCb(const tobas_msgs::msg::GeodeticCoordinates::ConstSharedPtr& _gnss_origin);
  void rcInputCb(const tobas_msgs::RCInput::ConstSharedPtr& _rcin);

  rclcpp_action::GoalResponse handleGoal(const rclcpp_action::GoalUUID& _uuid, const GoalPtr& _goal);
  rclcpp_action::CancelResponse handleCancel(const GoalHandlePtr& _gh);
  void execute(const GoalHandlePtr& _gh);
};

MulticopterMissionExecutorNode::MulticopterMissionExecutorNode(const rclcpp::NodeOptions& _options)
  : super(node::kMissionExecutor, nodeOptions_Default(_options))
{
  getStaticRosParams();

  angle_pub_ = createPublisher<tobas_command_msgs::Angle>(topic::kAngleCmd);
  pva_pub_ = createPublisher<tobas_command_msgs::PosVelAcc>(topic::kPosVelAccCmd);
  pvay_pub_ = createPublisher<tobas_command_msgs::PosVelAccYaw>(topic::kPosVelAccYawCmd);
  pvapy_pub_ = createPublisher<tobas_command_msgs::PosVelAccPitchYaw>(topic::kPosVelAccPitchYawCmd);

  odom_sub_ = createSubscriber(topic::kOdometry, &self::odomCb, this);
  setpoint_sub_ = createSubscriber(topic::kTrajSetpoint, &self::setpointCb, this);
  arming_sub_ = createSubscriber(topic::kArming, &self::armingCb, this);
  landed_sub_ = createSubscriber(topic::kLanded, &self::landedCb, this, ros2::qos::LatchedStateQoS());
  health_sub_ = createSubscriber(topic::kVehicleHealth, &self::healthCb, this);
  gnss_origin_sub_ = createSubscriber(topic::kGnssOrigin, &self::gnssOriginCb, this, ros2::qos::LatchedStateQoS());
  rcin_sub_ = createSubscriber(topic::kRcInput, &self::rcInputCb, this);

  as_ = createAction(action::kExecuteMission, &self::handleGoal, &self::handleCancel, &self::execute, this);
}

void MulticopterMissionExecutorNode::getStaticRosParams()
{
  wp_cfg_.max_hor_vel = getDoubleParam("waypoint/max_horizontal_velocity");
  wp_cfg_.max_hor_acc = getDoubleParam("waypoint/max_horizontal_accel");
  wp_cfg_.max_hor_jerk = getDoubleParam("waypoint/max_horizontal_jerk");
  wp_cfg_.max_ver_vel = getDoubleParam("waypoint/max_vertical_velocity");
  wp_cfg_.max_ver_acc = getDoubleParam("waypoint/max_vertical_accel");
  wp_cfg_.max_ver_jerk = getDoubleParam("waypoint/max_vertical_jerk");
  wp_cfg_.max_head_rate = getDoubleParam("waypoint/max_heading_rate");
  wp_cfg_.max_head_acc = getDoubleParam("waypoint/max_heading_accel");

  takeoff_cfg_.max_speed = getDoubleParam("takeoff/max_speed");
  takeoff_cfg_.max_accel = getDoubleParam("takeoff/max_accel");
  takeoff_cfg_.max_jerk = getDoubleParam("takeoff/max_jerk");

  land_cfg_.speed = getDoubleParam("land/speed");

  rtl_cfg_.min_alt = getDoubleParam("rtl/min_altitude");
}

bool MulticopterMissionExecutorNode::isManualControlEnabled() const
{
  // Requiring PASSED would let missions start during manual flight when monitoring is disabled (IGNORED).
  // Honor the last valid enable switch state even if RC updates stop.
  return health_ && health_->radio_link != VH::FAILED && rcin_ && rcin_->enable;
}

void MulticopterMissionExecutorNode::initializeCommand()
{
  const auto& odom = odom_->odom.odom;

  // Determine the initial command from the setpoint or current state.
  // Do not use the acceleration estimate because it may mostly contain vibration components.
  if (setpoint_) {
    const auto& sp = setpoint_->odom;
    if (sp.frame.p.isFinite()) {
      command_.pos = sp.frame.p;
    }
    else {
      command_.pos = odom.frame.p;
    }
    if (sp.frame.M.isFinite()) {
      sp.frame.M.getRPY(command_.rot.roll, command_.rot.pitch, command_.rot.yaw);
    }
    else {
      odom.frame.M.getRPY(command_.rot.roll, command_.rot.pitch, command_.rot.yaw);
    }
    if (sp.twist.vel.isFinite()) {
      command_.vel = odom.frame.M * sp.twist.vel;
    }
    else {
      command_.vel = odom.frame.M * odom.twist.vel;
    }
    if (sp.accel.linear.isFinite()) {
      command_.acc = odom.frame.M * sp.accel.linear;
    }
    else {
      command_.acc.setZero();
    }
  }
  else {
    command_.pos = odom.frame.p;
    odom.frame.M.getRPY(command_.rot.roll, command_.rot.pitch, command_.rot.yaw);
    command_.vel = odom.twist.vel;
    command_.acc.setZero();
  }
}

void MulticopterMissionExecutorNode::publishCommand(const rclcpp::Time& _stamp)
{
  // Set the command priority according to the mission priority.
  uint8_t cmd_priority;
  switch (mission_priority_) {
    case tobas_mission_msgs::msg::Priority::NORMAL:
      cmd_priority = tobas_command_msgs::msg::Priority::NORMAL;
      break;
    case tobas_mission_msgs::msg::Priority::DEFENSIVE:
      cmd_priority = tobas_command_msgs::msg::Priority::DEFENSIVE;
      break;
    default:
      TOBAS_ERROR("Invalid mission priority: ", static_cast<int>(mission_priority_));
      return;
  }

  {
    auto cmd = std::make_unique<tobas_command_msgs::Angle>();
    cmd->header.stamp = _stamp;
    cmd->priority.data = cmd_priority;
    cmd->angle = command_.rot;
    angle_pub_->publish(std::move(cmd));
  }

  {
    auto cmd = std::make_unique<tobas_command_msgs::PosVelAcc>();
    cmd->header.stamp = _stamp;
    cmd->priority.data = cmd_priority;
    cmd->pos = command_.pos;
    cmd->vel = command_.vel;
    cmd->acc = command_.acc;
    pva_pub_->publish(std::move(cmd));
  }

  {
    auto cmd = std::make_unique<tobas_command_msgs::PosVelAccYaw>();
    cmd->header.stamp = _stamp;
    cmd->priority.data = cmd_priority;
    cmd->pos = command_.pos;
    cmd->vel = command_.vel;
    cmd->acc = command_.acc;
    cmd->yaw = command_.rot.yaw;
    pvay_pub_->publish(std::move(cmd));
  }

  {
    auto cmd = std::make_unique<tobas_command_msgs::PosVelAccPitchYaw>();
    cmd->header.stamp = _stamp;
    cmd->priority.data = cmd_priority;
    cmd->pos = command_.pos;
    cmd->vel = command_.vel;
    cmd->acc = command_.acc;
    cmd->pitch = command_.rot.pitch;
    cmd->yaw = command_.rot.yaw;
    pvapy_pub_->publish(std::move(cmd));
  }
}

bool MulticopterMissionExecutorNode::armRotors(bool _arming)
{
  const auto req = std::make_shared<tobas_msgs::srv::SetArm::Request>();
  req->arming = _arming;

  const auto res = set_arm_sc_->sendRequestAndWait(req);
  if (!res) {
    TOBAS_ERROR("Failed to call '", service::kSetArm, "' service.");
    return false;
  }

  if (!res->success) {
    TOBAS_ERROR("Failed to set the arming status: ", res->message);
    return false;
  }

  return true;
}

void MulticopterMissionExecutorNode::brake()
{
  // Generate trajectories.
  const Eigen::Vector2d pxy0(command_.pos.x(), command_.pos.y());
  const Eigen::Vector2d vxy0(command_.vel.x(), command_.vel.y());
  const Eigen::Vector2d axy0(command_.acc.x(), command_.acc.y());
  const auto vxy0_norm = vxy0.norm();
  const auto dir_xy = vxy0_norm > 0.0 ? (vxy0 / vxy0_norm).eval() : Eigen::Vector2d::Zero();
  const traj::JerkLimitedVelocityTrajectory traj_xy(
    0.0, vxy0_norm, axy0.dot(dir_xy), 0.0, 0.0, wp_cfg_.max_hor_jerk, wp_cfg_.max_hor_acc);
  const traj::JerkLimitedVelocityTrajectory traj_z(
    command_.pos.z(), command_.vel.z(), command_.acc.z(), 0.0, 0.0, wp_cfg_.max_ver_jerk, wp_cfg_.max_ver_acc);

  // Get the duration.
  constexpr double kMinBrakeDuration = 0.1;  // [s]
  const auto duration = std::max(traj_xy.duration(), traj_z.duration());
  if (duration < kMinBrakeDuration) {
    return;  // Exit without publishing commands when already almost stopped.
  }
  TOBAS_INFO("The vehicle will stop in ", duration, " seconds.");

  // Publish trajectory commands.
  const auto start_time = now();
  rclcpp::Rate rate(kCommandRate, get_clock());
  while (rclcpp::ok()) {
    // Calculate the elapsed time from the start.
    const auto cur_time = now();
    const auto t = (cur_time - start_time).seconds();

    // Exit after all commands have been published.
    if (t > duration) {
      return;
    }

    // Get the target state at the current time.
    const auto traj_point_xy = traj_xy.get(t);
    const Eigen::Vector2d pxy = pxy0 + traj_point_xy.p * dir_xy;
    const Eigen::Vector2d vxy = traj_point_xy.v * dir_xy;
    const Eigen::Vector2d axy = traj_point_xy.a * dir_xy;
    const auto traj_point_z = traj_z.get(t);

    command_.pos.set(pxy.x(), pxy.y(), traj_point_z.p);
    command_.vel.set(vxy.x(), vxy.y(), traj_point_z.v);
    command_.acc.set(axy.x(), axy.y(), traj_point_z.a);

    // Publish the command.
    publishCommand(cur_time);

    rate.sleep();
  }
}

bool MulticopterMissionExecutorNode::handleExternalRequest(const GoalHandlePtr& _gh, const ResultPtr& _res)
{
  // Smoothly stop before exiting when the action is canceled.
  if (_gh->is_canceling()) {
    brake();
    _gh->canceled(_res);
    return false;
  }

  switch (status_) {
    case Status::kNoProblem:
      return true;
    case Status::kMissionSuperseded:
      _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::MISSION_SUPERSEDED;
      _res->error_message = "The mission was superseded by a new mission.";
      _gh->abort(_res);
      return false;
    case Status::kManualOverride:
      _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::MANUAL_OVERRIDE;
      _res->error_message = "Autopilot was overridden by manual control";
      _gh->abort(_res);
      return false;
    default:
      _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
      _res->error_message = "Invalid status: " + std::to_string(static_cast<int>(status_));
      _gh->abort(_res);
      return false;
  }
}

bool MulticopterMissionExecutorNode::ensureNavigationHealth(
  bool _require_gnss_fix,
  bool _require_horizontal_position_accuracy,
  const char* _mission_name,
  const GoalHandlePtr& _gh,
  const ResultPtr& _res)
{
  // Altitude control is the minimum navigation capability required by every autonomous flight mode.
  if (health_->vertical_position_accuracy != VH::PASSED) {
    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
    _res->error_message =
      std::string("The ") + _mission_name + " mission cannot continue because vertical position estimation inaccurate.";
    _gh->abort(_res);
    return false;
  }

  // A GNSS fix is required separately from estimator accuracy because geodetic missions depend on live GNSS data.
  if (_require_gnss_fix && health_->gnss_fix != VH::PASSED) {
    const auto error_message =
      std::string("The ") + _mission_name + " mission cannot continue because GNSS does not have a 3D fix.";

    // If airborne, let the landing controller select the available position axes.
    if (arming_->data) {
      TOBAS_WARN(error_message, " Starting an emergency landing.");
      if (!executeLand(Land(), _gh, _res)) {
        return false;
      }
    }

    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
    _res->error_message = error_message;
    _gh->abort(_res);
    return false;
  }

  // Horizontal position accuracy is not required for altitude-only landing.
  if (_require_horizontal_position_accuracy && health_->horizontal_position_accuracy != VH::PASSED) {
    const auto error_message = std::string("The ") + _mission_name +
                               " mission cannot continue because horizontal position estimation inaccurate.";

    // If airborne, replace the invalid horizontal position command with an altitude-only landing command.
    if (arming_->data) {
      TOBAS_WARN(error_message, " Starting an altitude-only emergency landing.");
      if (!executeLand(Land(), _gh, _res)) {
        return false;
      }
    }

    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
    _res->error_message = error_message;
    _gh->abort(_res);
    return false;
  }

  return true;
}

void MulticopterMissionExecutorNode::recoverWaypointTimeout(const GoalHandlePtr& _gh, const ResultPtr& _res)
{
  if (!handleExternalRequest(_gh, _res)) {
    return;
  }

  if (!arming_->data || landed_->state == tobas_msgs::msg::LandedState::LANDED || health_->battery_voltage == VH::FAILED) {
    landAfterTimeout("Waypoint timed out. Skipping return to launch.", _gh, _res);
    return;
  }
  if (!launch_point_ || !gnss_origin_) {
    landAfterTimeout("Waypoint timed out and return to launch is unavailable. Landing.", _gh, _res);
    return;
  }

  TOBAS_WARN("Waypoint timed out. Returning to launch.");
  if (executeRTL(ReturnToLaunch(), _gh, _res)) {
    // Recovery succeeded, but the original mission must never resume.
    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::ACCEPTANCE_TIMEOUT;
    _res->error_message = "Waypoint timed out. Returned to launch and landed.";
    _gh->abort(_res);
  }
}

void MulticopterMissionExecutorNode::landAfterTimeout(const char* _reason, const GoalHandlePtr& _gh, const ResultPtr& _res)
{
  if (!handleExternalRequest(_gh, _res)) {
    return;
  }

  TOBAS_WARN(_reason);

  if (arming_->data) {
    if (landed_->state == tobas_msgs::msg::LandedState::LANDED) {
      // A takeoff may have timed out without ever leaving the ground.
      if (!armRotors(false)) {
        _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
        _res->error_message = "Failed to disarm after timeout on the ground.";
        _gh->abort(_res);
        return;
      }
    }
    else if (!executeLand(Land(), _gh, _res)) {
      return;  // Landing already handled the interruption or failure.
    }
  }

  _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::ACCEPTANCE_TIMEOUT;
  _res->error_message = _reason;
  _gh->abort(_res);
}

MulticopterMissionExecutorNode::PathResult MulticopterMissionExecutorNode::executeWaypoints(
  std::span<const Waypoint> _goals,
  const GoalHandlePtr& _gh,
  const ResultPtr& _res)
{
  if (_goals.empty()) {
    return PathResult::kReached;
  }

  if (!arming_->data) {
    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::INVALID_VEHICLE_STATE;
    _res->error_message = "The waypoint mission cannot be started because the vehicle is disarmed.";
    _gh->abort(_res);
    return PathResult::kInterrupted;
  }

  // A waypoint path is expressed in geodetic coordinates and controlled in all three position axes.
  if (!ensureNavigationHealth(true, true, "waypoint", _gh, _res)) {
    return PathResult::kInterrupted;
  }

  brake();

  const auto start_pos = command_.pos.clone();
  const auto start_rot = command_.rot.clone();

  // Waypoints are grouped into one continuous path until stop_at_waypoint requests an arrival check.
  std::vector<Eigen::Vector3d> path_points;
  path_points.push_back(start_pos.data);

  for (const auto& goal : _goals) {
    const auto goal_coord =
      geography_.geodeticToPlane(goal.latitude, goal.longitude, gnss_origin_->latitude, gnss_origin_->longitude);
    kdl::Vector goal_pos(goal_coord.east, goal_coord.north, NAN);  // wrt. the odometry frame
    switch (goal.altitude_frame) {
      case kRelativeToLaunch:
        if (!launch_point_) {
          _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
          _res->error_message = "Launch point is not set.";
          _gh->abort(_res);
          return PathResult::kInterrupted;
        }
        goal_pos.z(goal.altitude + launch_point_->z());
        break;
      case kMeanSeaLevel:
        goal_pos.z(goal.altitude - gnss_origin_->altitude);
        break;
      default:
        _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
        _res->error_message = "Invalid altitude frame type: " + std::to_string(goal.altitude_frame);
        _gh->abort(_res);
        return PathResult::kInterrupted;
    }
    path_points.push_back(goal_pos.data);
  }

  auto max_hor_vel = wp_cfg_.max_hor_vel;
  auto max_hor_acc = wp_cfg_.max_hor_acc;
  auto max_hor_jerk = wp_cfg_.max_hor_jerk;
  auto max_ver_vel = wp_cfg_.max_ver_vel;
  auto max_ver_acc = wp_cfg_.max_ver_acc;
  auto max_ver_jerk = wp_cfg_.max_ver_jerk;
  auto max_head_rate = wp_cfg_.max_head_rate;
  for (const auto& goal : _goals) {
    max_hor_vel = selectConservativeLimit(max_hor_vel, goal.max_horizontal_velocity);
    max_hor_acc = selectConservativeLimit(max_hor_acc, goal.max_horizontal_accel);
    max_hor_jerk = selectConservativeLimit(max_hor_jerk, goal.max_horizontal_jerk);
    max_ver_vel = selectConservativeLimit(max_ver_vel, goal.max_vertical_velocity);
    max_ver_acc = selectConservativeLimit(max_ver_acc, goal.max_vertical_accel);
    max_ver_jerk = selectConservativeLimit(max_ver_jerk, goal.max_vertical_jerk);
    max_head_rate = selectConservativeLimit(max_head_rate, goal.max_heading_rate);
  }

  // A 3D path advances along one scalar trajectory `s(t)`.
  // Convert xy/z constraints to limits along `s`, then use the minimum.
  const CatmullRomPath path(std::move(path_points));
  const auto path_component_scale = getMaxPathComponentScale(path);
  const auto max_path_vel = selectPathConstraintLimit(max_hor_vel, max_ver_vel, path_component_scale);
  const auto max_path_acc = selectPathConstraintLimit(max_hor_acc, max_ver_acc, path_component_scale);
  const auto max_path_jerk = selectPathConstraintLimit(max_hor_jerk, max_ver_jerk, path_component_scale);

  const auto path_length = path.length();
  const traj::JerkLimitedTrajectory traj_path(0.0, path_length, max_path_jerk, max_path_acc, max_path_vel);

  const auto roll_duration = std::abs(start_rot.roll) / kAttitudeRate;
  const traj::LinearSpline traj_roll(start_rot.roll, 0.0, roll_duration);

  const auto pitch_duration = std::abs(start_rot.pitch) / kAttitudeRate;
  const traj::LinearSpline traj_pitch(start_rot.pitch, 0.0, pitch_duration);

  const auto duration = algo::max(traj_path.duration(), traj_roll.duration(), traj_pitch.duration());
  TOBAS_INFO("Moving along the waypoint path will take ", duration, " seconds.");

  const auto auto_heading = std::ranges::any_of(_goals, [](const auto& _goal) { return _goal.auto_heading; });
  const auto& final_goal = _goals.back();
  const auto final_goal_pos = path.get(path_length).pos;

  const auto start_time = now();
  auto prev_time = start_time;
  rclcpp::Rate rate(kCommandRate, get_clock());
  while (rclcpp::ok()) {
    if (!handleExternalRequest(_gh, _res)) {
      return PathResult::kInterrupted;
    }
    if (!ensureNavigationHealth(true, true, "waypoint", _gh, _res)) {
      return PathResult::kInterrupted;
    }

    const auto cur_time = now();
    const auto t = (cur_time - start_time).seconds();
    const auto dt = (cur_time - prev_time).seconds();
    prev_time = cur_time;

    // `traj_point.p`, `traj_point.v`, and `traj_point.a` are states along path arc length `s`.
    // Map them to 3D position, tangent, and curvature with `CatmullRomPath`.
    const auto traj_point = traj_path.get(t);
    const auto path_point = path.get(traj_point.p);
    command_.pos.data = path_point.pos;
    command_.vel.data = path_point.tangent * traj_point.v;
    command_.acc.data = path_point.tangent * traj_point.a + path_point.curvature * math::sqr(traj_point.v);

    auto yaw = command_.rot.yaw;
    if (auto_heading) {
      const auto tangent_xy_norm = std::hypot(path_point.tangent.x(), path_point.tangent.y());
      if (tangent_xy_norm > 0.0) {
        const auto desired_yaw = std::atan2(path_point.tangent.y(), path_point.tangent.x());
        const auto yaw_diff = algo::wrapPi(desired_yaw - yaw);
        const auto max_yaw_step = max_head_rate * dt;
        yaw = algo::wrapPi(yaw + std::clamp(yaw_diff, -max_yaw_step, max_yaw_step));
      }
    }
    command_.rot.set(traj_roll.get(t).p, traj_pitch.get(t).p, yaw);

    publishCommand(cur_time);

    // Publish the endpoint before checking arrival, even if a delayed cycle crosses both deadlines.
    if (t > duration) {
      const auto pos_err = final_goal_pos - odom_->odom.odom.frame.p;
      const auto xy_err_abs = std::hypot(pos_err.x(), pos_err.y());
      const auto z_err_abs = std::abs(pos_err.z());
      const auto hor_ok = final_goal.acceptance_radius <= 0.0 || xy_err_abs < final_goal.acceptance_radius;
      const auto ver_ok = final_goal.altitude_tolerance <= 0.0 || z_err_abs < final_goal.altitude_tolerance;
      if (hor_ok && ver_ok) {
        return PathResult::kReached;
      }
      if (final_goal.timeout > 0.0 && t >= duration + final_goal.timeout) {
        TOBAS_WARN("Arrival timed out. Horizontal error: ", xy_err_abs, " m, altitude error: ", z_err_abs, " m.");
        return PathResult::kTimedOut;
      }
    }

    rate.sleep();
  }

  return PathResult::kInterrupted;
}

bool MulticopterMissionExecutorNode::executeTakeoff(const Takeoff& _goal, const GoalHandlePtr& _gh, const ResultPtr& _res)
{
  // Verify that the vehicle is disarmed.
  if (arming_->data) {
    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::INVALID_VEHICLE_STATE;
    _res->error_message = "The takeoff mission cannot be started because the vehicle is already armed.";
    _gh->abort(_res);
    return false;
  }

  // Relative-altitude takeoff uses only local odometry; mean-sea-level altitude additionally depends on GNSS.
  const auto require_gnss_fix = (_goal.altitude_frame == kMeanSeaLevel);
  if (!ensureNavigationHealth(require_gnss_fix, true, "takeoff", _gh, _res)) {
    return false;
  }

  // Arm rotors
  if (!armRotors(true)) {
    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
    _res->error_message = "Failed to arm the vehicle.";
    _gh->abort(_res);
    return false;
  }

  // Get the initial target state.
  const auto start_pos = command_.pos.clone();
  const auto start_yaw = command_.rot.yaw;

  // Determine the target altitude.
  double tar_z;  // wrt. the odometry frame
  switch (_goal.altitude_frame) {
    case kRelativeToLaunch:
      tar_z = start_pos.z() + _goal.altitude;
      break;
    case kMeanSeaLevel:
      tar_z = _goal.altitude - gnss_origin_->altitude;
      break;
    default:
      _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
      _res->error_message = "Invalid altitude frame type: " + std::to_string(_goal.altitude_frame);
      _gh->abort(_res);
      return false;
  }

  // Determine constraints.
  const auto max_speed = isPositive(_goal.max_speed) ? _goal.max_speed : takeoff_cfg_.max_speed;
  const auto max_accel = isPositive(_goal.max_accel) ? _goal.max_accel : takeoff_cfg_.max_accel;
  const auto max_jerk = isPositive(_goal.max_jerk) ? _goal.max_jerk : takeoff_cfg_.max_jerk;

  // Generate the trajectory.
  const traj::JerkLimitedTrajectory traj_z(start_pos.z(), tar_z, max_jerk, max_accel, max_speed);

  // Get the duration.
  const auto duration = traj_z.duration();
  TOBAS_INFO("Takeoff will take ", duration, " seconds.");

  // Publish trajectory commands.
  const auto start_time = now();
  rclcpp::Rate rate(kCommandRate, get_clock());
  while (rclcpp::ok()) {
    // Check whether the mission can continue.
    if (!handleExternalRequest(_gh, _res)) {
      return false;
    }
    if (!ensureNavigationHealth(require_gnss_fix, true, "takeoff", _gh, _res)) {
      return false;
    }

    // Calculate the elapsed time from the start.
    const auto cur_time = now();
    const auto t = (cur_time - start_time).seconds();

    // Create the command.
    const auto traj_point_z = traj_z.get(t);
    command_.pos.set(start_pos.x(), start_pos.y(), traj_point_z.p);
    command_.vel = kdl::Vector::Z(traj_point_z.v);
    command_.acc = kdl::Vector::Z(traj_point_z.a);
    command_.rot.set(0.0, 0.0, start_yaw);

    // Publish the command.
    publishCommand(cur_time);

    // Succeed after all commands have been published and the vehicle is within tolerance.
    if (t > duration) {
      const auto& cur_pos = odom_->odom.odom.frame.p;
      const auto alt_err_abs = std::abs(tar_z - cur_pos.z());
      if (_goal.altitude_tolerance <= 0.0 || alt_err_abs < _goal.altitude_tolerance) {
        return true;
      }
      if (_goal.timeout > 0.0 && t >= duration + _goal.timeout) {
        landAfterTimeout("Takeoff altitude timed out. Landing if airborne.", _gh, _res);
        return false;
      }
    }

    rate.sleep();
  }

  return false;
}

bool MulticopterMissionExecutorNode::executeLand(const Land& _goal, const GoalHandlePtr& _gh, const ResultPtr& _res)
{
  // Verify that the vehicle is armed.
  if (!arming_->data) {
    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::INVALID_VEHICLE_STATE;
    _res->error_message = "The land mission cannot be started because the vehicle is disarmed.";
    _gh->abort(_res);
    return false;
  }

  // Check when the land command starts, since the mission may have been accepted before takeoff.
  using LS = tobas_msgs::msg::LandedState;
  if (!landed_ || (landed_->state != LS::AIRBORNE && landed_->state != LS::LANDING_SUSPECT)) {
    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::INVALID_VEHICLE_STATE;
    _res->error_message = "Landing requires an initial state of AIRBORNE or LANDING_SUSPECT.";
    _gh->abort(_res);
    return false;
  }

  // Landing can continue without GNSS or horizontal position, but it always requires a valid altitude estimate.
  if (!ensureNavigationHealth(false, false, "land", _gh, _res)) {
    return false;
  }

  // Get the initial target state.
  const auto start_pos = command_.pos.clone();
  const auto start_rot = command_.rot.clone();

  // If horizontal position is unreliable at the start of landing, use altitude control only until touchdown.
  auto do_horizontal_control = (health_->horizontal_position_accuracy == tobas_msgs::msg::VehicleHealth::PASSED);
  if (!do_horizontal_control) {
    TOBAS_WARN("Horizontal position is unavailable. Landing with altitude control only.");
  }

  // Brake horizontally while transitioning to the requested descent speed.
  const Eigen::Vector2d vxy0(command_.vel.x(), command_.vel.y());
  const Eigen::Vector2d axy0(command_.acc.x(), command_.acc.y());
  const auto vxy0_norm = do_horizontal_control ? vxy0.norm() : 0.0;
  const auto dir_xy = vxy0_norm > 0.0 ? (vxy0 / vxy0_norm).eval() : Eigen::Vector2d::Zero();
  const traj::JerkLimitedVelocityTrajectory traj_xy(
    0.0, vxy0_norm, axy0.dot(dir_xy), 0.0, 0.0, wp_cfg_.max_hor_jerk, wp_cfg_.max_hor_acc);
  const auto speed = isPositive(_goal.speed) ? static_cast<double>(_goal.speed) : land_cfg_.speed;
  const traj::JerkLimitedVelocityTrajectory traj_z(
    start_pos.z(), command_.vel.z(), command_.acc.z(), -speed, 0.0, wp_cfg_.max_ver_jerk, wp_cfg_.max_ver_acc);

  // Generate attitude trajectories.
  const auto roll_duration = std::abs(start_rot.roll) / kAttitudeRate;
  const auto pitch_duration = std::abs(start_rot.pitch) / kAttitudeRate;
  const traj::LinearSpline traj_roll(start_rot.roll, 0.0, roll_duration);
  const traj::LinearSpline traj_pitch(start_rot.pitch, 0.0, pitch_duration);

  // Descend while restoring attitude.
  const auto start_time = now();
  rclcpp::Rate rate(kCommandRate, get_clock());
  for (auto cur_time = start_time; rclcpp::ok(); cur_time = now()) {
    // Check whether the mission can continue.
    if (!handleExternalRequest(_gh, _res)) {
      return false;
    }
    if (!ensureNavigationHealth(false, false, "land", _gh, _res)) {
      return false;
    }

    if (do_horizontal_control && health_->horizontal_position_accuracy != tobas_msgs::msg::VehicleHealth::PASSED) {
      TOBAS_WARN("Horizontal position became inaccurate. Switching to altitude-only landing.");
      do_horizontal_control = false;
    }

    // Calculate the target pose at the current time.
    const auto t = (cur_time - start_time).seconds();
    const auto point_z = traj_z.get(t);
    if (do_horizontal_control) {
      const auto point_xy = traj_xy.get(t);
      command_.pos.set(start_pos.x() + point_xy.p * dir_xy.x(), start_pos.y() + point_xy.p * dir_xy.y(), point_z.p);
      command_.vel.set(point_xy.v * dir_xy.x(), point_xy.v * dir_xy.y(), point_z.v);
      command_.acc.set(point_xy.a * dir_xy.x(), point_xy.a * dir_xy.y(), point_z.a);
    }
    else {
      // Follow the current horizontal estimate so the horizontal position error remains zero.
      const auto& odom = odom_->odom.odom;
      const auto& cur_pos = odom.frame.p;
      const auto cur_vel = odom.frame.M * odom.twist.vel;
      command_.pos.set(cur_pos.x(), cur_pos.y(), point_z.p);
      command_.vel.set(cur_vel.x(), cur_vel.y(), point_z.v);
      command_.acc.set(0.0, 0.0, point_z.a);
    }
    command_.rot.set(traj_roll.get(t).p, traj_pitch.get(t).p, start_rot.yaw);

    // Publish the command.
    publishCommand(cur_time);

    // Disarm only after the detector confirms landing during this command.
    if (landed_->state == LS::LANDED) {
      TOBAS_INFO("Landing detected. Stopping motors.");
      if (!armRotors(false)) {
        _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
        _res->error_message = "Failed to disarm rotors.";
        _gh->abort(_res);
        return false;
      }
      return true;
    }

    rate.sleep();
  }

  return false;
}

bool MulticopterMissionExecutorNode::executeRTL(
  const ReturnToLaunch& _goal,
  const GoalHandlePtr& _gh,
  const ResultPtr& _res)
{
  // Ref: [Return Mode | PX4](https://docs.px4.io/main/en/flight_modes/return)

  if (!launch_point_) {
    _res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
    _res->error_message = "The RTL mission cannot be started because the launch point is not set.";
    _gh->abort(_res);
    return false;
  }

  // RTL requires GNSS for global navigation and accurate horizontal position to return to the launch point.
  if (!ensureNavigationHealth(true, true, "RTL", _gh, _res)) {
    return false;
  }

  // Pause before starting.
  brake();

  // Create a waypoint goal.
  Waypoint wp;
  wp.altitude_frame = AltitudeFrame::kRelativeToLaunch;
  wp.max_horizontal_velocity = _goal.max_horizontal_velocity;
  wp.max_horizontal_accel = _goal.max_horizontal_accel;
  wp.max_vertical_velocity = _goal.max_vertical_velocity;
  wp.max_horizontal_jerk = _goal.max_horizontal_jerk;
  wp.max_vertical_accel = _goal.max_vertical_accel;
  wp.max_vertical_jerk = _goal.max_vertical_jerk;
  wp.max_heading_rate = _goal.max_heading_rate;
  wp.max_heading_accel = _goal.max_heading_accel;
  wp.acceptance_radius = _goal.acceptance_radius;
  wp.altitude_tolerance = _goal.altitude_tolerance;
  wp.timeout = _goal.timeout;

  // Fly the climb or return leg as a single waypoint. Continue RTL only if the leg succeeds.
  const auto fly_leg = [&]()
  {
    switch (executeWaypoints(std::span<const Waypoint>(&wp, 1), _gh, _res)) {
      case PathResult::kReached:
        return true;
      case PathResult::kTimedOut:
        // Do not attempt another return after a failed climb or return leg.
        landAfterTimeout("Return to launch timed out. Landing.", _gh, _res);
        return false;
      case PathResult::kInterrupted:
        return false;
      default:
        throw;
    }
  };

  // Determine the target altitude.
  const auto& cur_pos = odom_->odom.odom.frame.p;
  const auto cur_alt = cur_pos.z() - launch_point_->z();
  const auto xy_dist = std::hypot(launch_point_->x() - cur_pos.x(), launch_point_->y() - cur_pos.y());
  const auto min_alt_goal = _goal.min_altitude > 0.0 ? _goal.min_altitude : rtl_cfg_.min_alt;
  const auto min_alt = std::min<double>(min_alt_goal, xy_dist);  // 45-degree inverted cone rule.
  wp.altitude = std::max(cur_alt, min_alt);

  // Climb to the RTL minimum altitude if the current altitude is lower.
  if (cur_alt < min_alt) {
    const auto tar_coord =
      geography_.planeToGeodetic(cur_pos.x(), cur_pos.y(), gnss_origin_->latitude, gnss_origin_->longitude);
    wp.latitude = tar_coord.latitude;
    wp.longitude = tar_coord.longitude;
    wp.auto_heading = false;
    if (!fly_leg()) {
      return false;
    }
  }

  // Move to the arming point.
  const auto tar_coord =
    geography_.planeToGeodetic(launch_point_->x(), launch_point_->y(), gnss_origin_->latitude, gnss_origin_->longitude);
  wp.latitude = tar_coord.latitude;
  wp.longitude = tar_coord.longitude;
  wp.auto_heading = true;
  if (!fly_leg()) {
    return false;
  }

  // Land.
  return executeLand(Land(), _gh, _res);
}

void MulticopterMissionExecutorNode::odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom)
{
  odom_ = _odom;
}

void MulticopterMissionExecutorNode::setpointCb(const tobas_msgs::OdometryStamped::ConstSharedPtr& _setpoint)
{
  setpoint_ = _setpoint;
}

void MulticopterMissionExecutorNode::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  // Initialize.
  if (!arming_) {
    arming_ = _arming;
    set_arm_sc_.emplace(shared_from_this(), service::kSetArm);
    return;
  }

  // Save the arming point.
  if (!arming_->data && _arming->data) {
    if (odom_) {
      launch_point_.emplace(odom_->odom.odom.frame.p);
    }
  }

  // Reset the arming point and setpoint when disarmed.
  if (arming_->data && !_arming->data) {
    launch_point_.reset();
    setpoint_.reset();
  }

  arming_ = _arming;
}

void MulticopterMissionExecutorNode::landedCb(const tobas_msgs::msg::LandedState::ConstSharedPtr& _landed)
{
  landed_ = _landed;
}

void MulticopterMissionExecutorNode::healthCb(const tobas_msgs::msg::VehicleHealth::ConstSharedPtr& _health)
{
  health_ = _health;
}

void MulticopterMissionExecutorNode::gnssOriginCb(
  const tobas_msgs::msg::GeodeticCoordinates::ConstSharedPtr& _gnss_origin)
{
  gnss_origin_ = _gnss_origin;
}

void MulticopterMissionExecutorNode::rcInputCb(const tobas_msgs::RCInput::ConstSharedPtr& _rcin)
{
  switch (_rcin->status) {
    case tobas_msgs::msg::RCInput::STATUS_OK:
      // FRAME_LOST and TIMEOUT leave enable at its default of false.
      // Caching either message could let `handleGoal()` accept a mission while the pilot still has manual control.
      rcin_ = _rcin;

      // Latch the override here so the mission loop detects it
      // even if the pilot switches manual control off again before the next call to `handleExternalRequest()`.
      if (is_executing_ && isManualControlEnabled()) {
        status_ = Status::kManualOverride;
      }

      break;
    case tobas_msgs::msg::RCInput::STATUS_FAILSAFE:
      // Clear the input immediately so a stale enable signal cannot trigger a manual override.
      rcin_.reset();

      break;
  }
}

rclcpp_action::GoalResponse
MulticopterMissionExecutorNode::handleGoal(const rclcpp_action::GoalUUID&, const GoalPtr& _goal)
{
  TOBAS_INFO("A new mission has been uploaded.");

  if (_goal->mission.items.empty()) {
    TOBAS_WARN("The mission has no commands.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  // Check mission priority.
  const auto& new_priority = _goal->priority.data;
  if (new_priority > tobas_mission_msgs::msg::Priority::DEFENSIVE) {
    TOBAS_WARN("Invalid mission priority: ", static_cast<int>(new_priority));
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (is_executing_) {
    if (new_priority < mission_priority_) {
      TOBAS_WARN("The mission cannot be executed because its priority is lower than the one currently being executed.");
      return rclcpp_action::GoalResponse::REJECT;
    }
  }

  // Check the essential topics.
  if (!odom_) {
    TOBAS_WARN("Odometry has not been received yet.");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (!arming_) {
    TOBAS_WARN("Arming status has not been received yet.");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (!landed_) {
    TOBAS_WARN("Landed state has not been received yet.");
    return rclcpp_action::GoalResponse::REJECT;
  }
  if (!health_) {
    TOBAS_WARN("Vehicle health has not been received yet.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  // Reject the mission if manual control is enabled.
  if (isManualControlEnabled()) {
    TOBAS_WARN("Mission cannot be executed while manual control is enabled.");
    return rclcpp_action::GoalResponse::REJECT;
  }

  // Snapshot the navigation health used for admission checks. Execution loops check the latest health continuously.
  const auto gnss_fixed = (health_->gnss_fix == VH::PASSED);
  const auto horizontal_position_accurate = (health_->horizontal_position_accuracy == VH::PASSED);
  const auto vertical_position_accurate = (health_->vertical_position_accuracy == VH::PASSED);
  auto armed = arming_->data;
  for (const auto& [idx, item] : std::views::enumerate(_goal->mission.items)) {
    const auto cmd_number = idx + 1;

    switch (item.type) {
      case kWaypoint: {
        const auto waypoint = st::fromBytes<Waypoint>(item.data);

        if (waypoint.latitude < -90 || 90 < waypoint.latitude) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Invalid target latitude.");
          return rclcpp_action::GoalResponse::REJECT;
        }
        if (waypoint.longitude < -180 || 180 < waypoint.longitude) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Invalid target longitude.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!armed) {
          TOBAS_WARN("Mission No. ", cmd_number, ": The vehicle must be armed before a waypoint command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!gnss_origin_) {
          TOBAS_WARN("Mission No. ", cmd_number, ": GNSS origin is required for a waypoint command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!gnss_fixed) {
          TOBAS_WARN("Mission No. ", cmd_number, ": GNSS 3D fix is required for a waypoint command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!horizontal_position_accurate) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Accurate horizontal position is required for a waypoint command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!vertical_position_accurate) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Accurate vertical position is required for a waypoint command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        break;
      }
      case kTakeoff: {
        const auto takeoff = st::fromBytes<Takeoff>(item.data);

        if (takeoff.altitude <= 0.0) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Target altitude must be positive.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (armed) {
          TOBAS_WARN("Mission No. ", cmd_number, ": The vehicle must be disarmed before a takeoff command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (takeoff.altitude_frame == kMeanSeaLevel) {
          if (!gnss_origin_) {
            TOBAS_WARN("Mission No. ", cmd_number, ": GNSS origin is required for a mean-sea-level takeoff command.");
            return rclcpp_action::GoalResponse::REJECT;
          }

          if (!gnss_fixed) {
            TOBAS_WARN("Mission No. ", cmd_number, ": GNSS 3D fix is required for a mean-sea-level takeoff command.");
            return rclcpp_action::GoalResponse::REJECT;
          }
        }

        if (!horizontal_position_accurate) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Accurate horizontal position is required for a takeoff command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!vertical_position_accurate) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Accurate vertical position is required for a takeoff command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!health_->ok) {
          TOBAS_WARN("Mission No. ", cmd_number, ": The vehicle cannot takeoff because the pre-arm check failed.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        armed = true;

        break;
      }
      case kLand: {
        if (!armed) {
          TOBAS_WARN("Mission No. ", cmd_number, ": The vehicle must be armed before a land command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!vertical_position_accurate) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Accurate vertical position is required for a land command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        armed = false;

        break;
      }
      case kReturnToLaunch: {
        if (!armed) {
          TOBAS_WARN("Mission No. ", cmd_number, ": The vehicle must be armed before a RTL command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!gnss_origin_) {
          TOBAS_WARN("Mission No. ", cmd_number, ": GNSS origin is required for an RTL command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!gnss_fixed) {
          TOBAS_WARN("Mission No. ", cmd_number, ": GNSS 3D fix is required for an RTL command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!horizontal_position_accurate) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Accurate horizontal position is required for an RTL command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        if (!vertical_position_accurate) {
          TOBAS_WARN("Mission No. ", cmd_number, ": Accurate vertical position is required for an RTL command.");
          return rclcpp_action::GoalResponse::REJECT;
        }

        armed = false;

        break;
      }
      default: {
        TOBAS_ERROR("Invalid mission type: ", static_cast<int>(item.type));
        return rclcpp_action::GoalResponse::REJECT;
      }
    }
  }

  // Update the mission priority.
  mission_priority_ = new_priority;

  // Request interruption if an old mission is running.
  if (is_executing_) {
    status_ = Status::kMissionSuperseded;
  }

  return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
}

rclcpp_action::CancelResponse MulticopterMissionExecutorNode::handleCancel(const GoalHandlePtr&)
{
  TOBAS_INFO("Mission cancellation has been requested.");

  if (!is_executing_) {
    TOBAS_ERROR("No mission is in execution.");
    return rclcpp_action::CancelResponse::REJECT;
  }

  return rclcpp_action::CancelResponse::ACCEPT;
}

void MulticopterMissionExecutorNode::execute(const GoalHandlePtr& _gh)
{
  // Only one mission execution thread may update command at a time.
  const std::lock_guard lock(execution_mutex_);

  // A replacement mission starts from the last command, which may be newer than the setpoint.
  const bool inherit_command = status_ == Status::kMissionSuperseded && arming_->data;
  is_executing_ = true;
  status_ = Status::kNoProblem;

  if (!inherit_command) {
    initializeCommand();
  }

  // Create result.
  const auto res = std::make_shared<Result>();

  // Get goal.
  const auto goal = _gh->get_goal();

  // Execute mission.
  const auto& items = goal->mission.items;
  for (size_t idx = 0; idx < items.size();) {
    const auto cmd_number = idx + 1;
    TOBAS_INFO("Start mission No. ", cmd_number);

    // Publish the current mission number.
    const auto feedback = std::make_shared<Action::Feedback>();
    feedback->current_command_index = idx;
    _gh->publish_feedback(feedback);

    res->last_command_index = idx;

    const auto& cur_item = items[idx];
    switch (cur_item.type) {
      case kWaypoint: {
        std::vector<Waypoint> waypoints;
        for (; idx < items.size() && items[idx].type == kWaypoint; ++idx) {
          const auto waypoint = st::fromBytes<Waypoint>(items[idx].data);
          waypoints.push_back(waypoint);
          if (waypoint.stop_at_waypoint) {
            ++idx;
            break;
          }
        }
        res->last_command_index = idx - 1;
        switch (executeWaypoints(waypoints, _gh, res)) {
          case PathResult::kReached:
            break;
          case PathResult::kTimedOut:
            recoverWaypointTimeout(_gh, res);
            is_executing_ = false;
            return;
          case PathResult::kInterrupted:
            is_executing_ = false;
            return;
        }
        break;
      }
      case kTakeoff: {
        const auto takeoff = st::fromBytes<Takeoff>(cur_item.data);
        if (!executeTakeoff(takeoff, _gh, res)) {
          is_executing_ = false;
          return;
        }
        ++idx;
        break;
      }
      case kLand: {
        const auto land = st::fromBytes<Land>(cur_item.data);
        if (!executeLand(land, _gh, res)) {
          is_executing_ = false;
          return;
        }
        ++idx;
        break;
      }
      case kReturnToLaunch: {
        const auto rtl = st::fromBytes<ReturnToLaunch>(cur_item.data);
        if (!executeRTL(rtl, _gh, res)) {
          is_executing_ = false;
          return;
        }
        ++idx;
        break;
      }
      default: {
        res->error_code.data = tobas_mission_msgs::msg::ErrorCode::OTHER_ERROR;
        res->error_message = "Invalid mission type: " + std::to_string(cur_item.type);
        _gh->abort(res);
        is_executing_ = false;
        return;
      }
    }
  }

  res->error_code.data = tobas_mission_msgs::msg::ErrorCode::NO_ERROR;
  res->error_message.clear();
  _gh->succeed(res);
  is_executing_ = false;
}
}  // namespace tobas::mission

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::mission::MulticopterMissionExecutorNode)
