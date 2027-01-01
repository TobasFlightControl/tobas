// SPDX-License-Identifier: Apache-2.0
// Copyright (C) 2026 Tobas, Inc.

#pragma once

namespace tobas
{
static constexpr char kThrottledNS[] = "throttled";
static constexpr char kRemoteIfaceNS[] = "remote_interface";

namespace topic
{
// Model
static constexpr char kDrone[] = "drone";
static constexpr char kKdlTree[] = "kdl_tree";

// Sensor
static constexpr char kAirPressure[] = "air_pressure";
static constexpr char kBattery[] = "battery";
static constexpr char kCpu[] = "cpu";
static constexpr char kEngineState[] = "engine_state";
static constexpr char kGnss[] = "gnss";
static constexpr char kImuFilt[] = "imu_filtered";
static constexpr char kImuRaw[] = "imu_raw";
static constexpr char kJointStates[] = "joint_states_2";
static constexpr char kMagneticField[] = "magnetic_field";
static constexpr char kRcInput[] = "rc_input";
static constexpr char kRotorStates[] = "rotor_states";
static constexpr char kSbus[] = "sbus";

// State
static constexpr char kArming[] = "arming";
static constexpr char kDisturbanceForce[] = "disturbance_force";
static constexpr char kGnssOrigin[] = "gnss_origin";
static constexpr char kLanded[] = "landed";
static constexpr char kMagRef[] = "magnetic_field_ref";
static constexpr char kOdometry[] = "odom";
static constexpr char kRosbagState[] = "rosbag_state";
static constexpr char kTrajSetpoint[] = "trajectory_setpoint";
static constexpr char kFwTrajSetpoint[] = "fixed_wing_trajectory_setpoint";

// Diagnostics
static constexpr char kMessage[] = "message";
static constexpr char kRotorLiv[] = "rotor_liveliness";
static constexpr char kVehicleHealth[] = "vehicle_health";
static constexpr char kVibrationLevel[] = "vibration_level";

// Timing
static constexpr char kControlLatency[] = "control_latency";
static constexpr char kImuSamplingTime[] = "imu_sampling_time";

// Communication
static constexpr char kHeartbeat[] = "heartbeat";
static constexpr char kRemoteConnection[] = "remote_connection";

// External Input
static constexpr char kAdditionalAccel[] = "additional_acceleration";
static constexpr char kExternalPose[] = "external_pose";
static constexpr char kUserDefinedHealthStatus[] = "user_defined_health_status";

// Low-level Command
static constexpr char kIcePropulsionSystemCmd[] = "command/ice_propulsion_system";
static constexpr char kPwmCmd[] = "command/pwm_periods";
static constexpr char kRotorSpeedsCmd[] = "command/rotor_speeds";
static constexpr char kRotorThrustsCmd[] = "command/rotor_thrusts";

// High-level Command
static constexpr char kAccelCmd[] = "command/accel";
static constexpr char kAccelPitchYawCmd[] = "command/accel_pitch_yaw";
static constexpr char kAccelYawCmd[] = "command/accel_yaw";
static constexpr char kAngleCmd[] = "command/angle";
static constexpr char kAngleThrotCmd[] = "command/angle_throttle";
static constexpr char kAngleThrotVectorCmd[] = "command/angle_throttle_vector";
static constexpr char kPosVelAccCmd[] = "command/pos_vel_acc";
static constexpr char kPosVelAccPitchYawCmd[] = "command/pos_vel_acc_pitch_yaw";
static constexpr char kPosVelAccYawCmd[] = "command/pos_vel_acc_yaw";
static constexpr char kRateCmd[] = "command/rate";
static constexpr char kRateThrotCmd[] = "command/rate_throttle";
static constexpr char kRateThrotVectorCmd[] = "command/rate_throttle_vector";
static constexpr char kSpeedRollDpitchCmd[] = "command/speed_roll_delta_pitch";
static constexpr char kAileElevRudThrottleCmd[] = "command/aile_elev_rud_throttle";
static constexpr char kRollPitchSideSlipThrotVectorCmd[] = "command/roll_pitch_side_slip_throttle_vector";
static constexpr char kVelRollSideSlipModeCmd[] = "command/vel_roll_side_slip_mode";

// Joint Command
static constexpr char kJointEffCmd[] = "command/joint_efforts";
static constexpr char kJointPosCmd[] = "command/joint_positions";
static constexpr char kJointVelCmd[] = "command/joint_velocities";

// Manipulation
static constexpr char kEffCtrlJS[] = "joint_effort_controller/target_joint_states";
static constexpr char kEffCtrlLS[] = "joint_effort_controller/target_link_states";
static constexpr char kPosCtrlJS[] = "joint_position_controller/target_joint_states";
static constexpr char kPosCtrlLS[] = "joint_position_controller/target_link_states";
static constexpr char kVelCtrlJS[] = "joint_velocity_controller/target_joint_states";
static constexpr char kVelCtrlLS[] = "joint_velocity_controller/target_link_states";

// Feedback
static constexpr char kFWCtrlFeedback[] = "feedback/fixed_wing_controller";
static constexpr char kVtolCtrlFeedback[] = "feedback/vtol_controller";
static constexpr char kYAxisTiltVtolCtrlFeedback[] = "feedback/y_axis_tilt_vtol_controller";
static constexpr char kMRCtrlFeedback[] = "feedback/multirotor_controller";
static constexpr char kObsvFeedback[] = "feedback/observer";
}  // namespace topic

namespace service
{
static constexpr char kGetDynamicParams[] = "get_dynamic_parameters";
static constexpr char kSetArm[] = "set_arm";

static constexpr char kGetGnssOrigin[] = "get_gnss_origin";
static constexpr char kSetGnssOrigin[] = "set_gnss_origin";

static constexpr char kRosbagRecordStart[] = "rosbag_record_start";
static constexpr char kRosbagRecordStop[] = "rosbag_record_stop";
static constexpr char kRosbagClean[] = "rosbag_clean";

static constexpr char kAttachLoad[] = "attach_load";
static constexpr char kDetachLoad[] = "detach_load";

static constexpr char kConfigureImuLowPassFilter[] = "configure_imu_lowpass_filter";
static constexpr char kConfigureImuRpmFilter[] = "configure_imu_rpm_filter";
static constexpr char kSetRpmControlGains[] = "set_rpm_control_gains";
}  // namespace service

namespace action
{
static constexpr char kExecuteMission[] = "execute_mission";
}  // namespace action

namespace param
{
static constexpr char kRpmControlGainPrefix[] = "rpm_control_gain/";
}  // namespace param

namespace node
{
static constexpr char kImuFilterConfigServer[] = "imu_filter_config_server";
static constexpr char kRpmControlConfigServer[] = "rpm_control_config_server";
static constexpr char kObserver[] = "observer";
static constexpr char kController[] = "controller";
static constexpr char kRcTeleop[] = "rc_teleop";
static constexpr char kMissionExecutor[] = "mission_executor";
}  // namespace node

namespace comm
{
static constexpr int kDomainId = 20;
}  // namespace comm
}  // namespace tobas
