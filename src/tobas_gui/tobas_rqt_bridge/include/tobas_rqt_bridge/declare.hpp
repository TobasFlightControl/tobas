// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <QMetaType>

#include <tobas_msgs/msg/arming.hpp>
#include <tobas_msgs/msg/battery.hpp>
#include <tobas_msgs/msg/cpu.hpp>
#include <tobas_msgs/msg/engine_state.hpp>
#include <tobas_msgs/msg/fluid_pressure.hpp>
#include <tobas_msgs/msg/heartbeat.hpp>
#include <tobas_msgs/msg/joint_state_array.hpp>
#include <tobas_msgs/msg/message.hpp>
#include <tobas_msgs/msg/rosbag_state.hpp>
#include <tobas_msgs/msg/rotor_liveliness_array.hpp>
#include <tobas_msgs/msg/rotor_state_array.hpp>
#include <tobas_msgs/msg/sbus.hpp>
#include <tobas_msgs/msg/vehicle_health.hpp>
#include <tobas_msgs_adapter/gnss.hpp>
#include <tobas_msgs_adapter/imu.hpp>
#include <tobas_msgs_adapter/magnetic_field.hpp>
#include <tobas_msgs_adapter/odometry_with_covariance_stamped.hpp>
#include <tobas_msgs_adapter/rc_input.hpp>
#include <tobas_real_msgs/msg/rtcm_status.hpp>

// Topics handled by `tobas_ros_interface` that flow from FC to PC.
Q_DECLARE_METATYPE(tobas_msgs::msg::Arming::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::Battery::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::Cpu::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::EngineState::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::FluidPressure::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::Heartbeat::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::JointStateArray::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::Message::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::VehicleHealth::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::RosbagState::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::RotorLivelinessArray::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::RotorStateArray::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::msg::Sbus::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::Gnss::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::Imu::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::MagneticField::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_msgs::RCInput::ConstSharedPtr);
Q_DECLARE_METATYPE(tobas_real_msgs::msg::RtcmStatus::ConstSharedPtr);
