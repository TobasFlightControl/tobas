// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <memory>
#include <optional>

#include <tobas_constants/ros.hpp>
#include <tobas_dsp/low_pass_filter.hpp>
#include <tobas_math/core.hpp>
#include <tobas_node/node.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_ros2_tools/time.hpp>
#include <tobas_std_tools/timestamped_buffer.hpp>
#include <tobas_tools/util.hpp>

#include <tobas_drone_msgs_adapter/drone.hpp>
#include <tobas_msgs/msg/arming.hpp>
#include <tobas_msgs/msg/battery.hpp>
#include <tobas_msgs/msg/cpu.hpp>
#include <tobas_msgs/msg/latency.hpp>
#include <tobas_msgs/msg/rotor_liveliness_array.hpp>
#include <tobas_msgs/msg/user_defined_health_status.hpp>
#include <tobas_msgs/msg/vehicle_health.hpp>
#include <tobas_msgs_adapter/gnss.hpp>
#include <tobas_msgs_adapter/magnetic_field.hpp>
#include <tobas_msgs_adapter/odometry_with_covariance_stamped.hpp>
#include <tobas_msgs_adapter/rc_input.hpp>
#include <tobas_msgs_adapter/vibration_level.hpp>

using namespace std::chrono_literals;

namespace tobas
{
class HealthMonitorNode : public BaseNode
{
  using self = HealthMonitorNode;
  using super = BaseNode;

public:
  explicit HealthMonitorNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  struct DoCheck
  {
    bool realtime_compliance;
    bool battery_voltage;
    bool cpu_temperature;
    bool radio_link;
    bool rotor_links;
    bool attitude_level;
    bool gnss_fix;
    bool position_stability;
    bool horizontal_position_accuracy;
    bool vertical_position_accuracy;
    bool attitude_accuracy;
    bool heading_accuracy;
    bool mag_offset;
    bool mag_alignment;
    bool vibration_level;
    bool user_defined_condition;
  } do_check_;

  Drone::ConstSharedPtr drone_;
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;

  tobas_msgs::msg::Battery::ConstSharedPtr battery_;
  tobas_msgs::msg::Cpu::ConstSharedPtr cpu_;
  tobas_msgs::msg::RotorLivelinessArray::ConstSharedPtr rotor_liv_;
  tobas_msgs::msg::Latency::ConstSharedPtr sampling_time_;
  tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr odom_;
  tobas_msgs::Gnss::ConstSharedPtr gnss_;
  tobas_msgs::MagneticField::ConstSharedPtr mag_;
  tobas_msgs::MagneticField::ConstSharedPtr mag_ref_;
  tobas_msgs::VibrationLevel::ConstSharedPtr vibe_;
  tobas_msgs::msg::UserDefinedHealthStatus::ConstSharedPtr user_health_;

  builtin_interfaces::msg::Time t_last_rt_violation_;
  bool batt_voltage_ok_ = true;
  builtin_interfaces::msg::Time t_last_voltage_ok_, t_last_voltage_ng_;
  std::optional<builtin_interfaces::msg::Time> t_last_valid_rcin_;
  bool gnss_fixed_ = false;
  builtin_interfaces::msg::Time t_last_gnss_fix_, t_last_gnss_no_fix_;
  std::array<st::TimestampedBufferDouble, 3> pos_bufs_;
  dsp::LowPassFilter<kdl::Vector> mag_B_lpf_, mag_W_lpf_;

  bool last_ok_ = false;

  ros2::PublisherPtr<tobas_msgs::msg::VehicleHealth> health_pub_;

  ros2::SubscriberPtr<Drone> drone_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Arming> arming_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Battery> batt_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Cpu> cpu_sub_;
  ros2::SubscriberPtr<tobas_msgs::RCInput> rcin_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::RotorLivelinessArray> rotor_liv_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::Latency> sampling_time_sub_;
  ros2::SubscriberPtr<tobas_msgs::OdometryWithCovarianceStamped> odom_sub_;
  ros2::SubscriberPtr<tobas_msgs::Gnss> gnss_sub_;
  ros2::SubscriberPtr<tobas_msgs::MagneticField> mag_sub_;
  ros2::SubscriberPtr<tobas_msgs::MagneticField> mag_ref_sub_;
  ros2::SubscriberPtr<tobas_msgs::VibrationLevel> vibe_sub_;
  ros2::SubscriberPtr<tobas_msgs::msg::UserDefinedHealthStatus> user_health_sub_;

  ros2::TimerPtr main_timer_;

  void getStaticRosParams();
  std::unique_ptr<tobas_msgs::msg::VehicleHealth> createHealthMessage() const;
  void publishHealth();

  void droneCb(const Drone::ConstSharedPtr& _drone);
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
  void battCb(const tobas_msgs::msg::Battery::ConstSharedPtr& _battery);
  void cpuCb(const tobas_msgs::msg::Cpu::ConstSharedPtr& _cpu);
  void rcInputCb(const tobas_msgs::RCInput::ConstSharedPtr& _rcin);
  void rotorLivCb(const tobas_msgs::msg::RotorLivelinessArray::ConstSharedPtr& _rotor_liv);
  void samplingTimeCb(const tobas_msgs::msg::Latency::ConstSharedPtr& _sampling_time);
  void odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom);
  void gnssCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss);
  void magCb(const tobas_msgs::MagneticField::ConstSharedPtr& _mag);
  void magRefCb(const tobas_msgs::MagneticField::ConstSharedPtr& _mag_ref);
  void vibrationLevelCb(const tobas_msgs::VibrationLevel::ConstSharedPtr& _vibe);
  void userDefinedHealthStatusCb(const tobas_msgs::msg::UserDefinedHealthStatus::ConstSharedPtr& _user_health);
};

HealthMonitorNode::HealthMonitorNode(const rclcpp::NodeOptions& _options)
  : super("health_monitor", nodeOptions_Default(_options))
  , t_last_rt_violation_(now())
  , pos_bufs_{ st::TimestampedBufferDouble(5s), st::TimestampedBufferDouble(5s), st::TimestampedBufferDouble(5s) }
{
  getStaticRosParams();

  constexpr double kMagLpfCutoff = 1.0;  // [s]
  mag_B_lpf_.setCutoffFrequency(kMagLpfCutoff);
  mag_W_lpf_.setCutoffFrequency(kMagLpfCutoff);

  health_pub_ = createPublisher<tobas_msgs::msg::VehicleHealth>(topic::kVehicleHealth);

  drone_sub_ = createSubscriber(topic::kDrone, &self::droneCb, this, ros2::qos::LatchedStateQoS());
  arming_sub_ = createSubscriber(topic::kArming, &self::armingCb, this);
  batt_sub_ = createSubscriber(addThrotNS(topic::kBattery), &self::battCb, this);
  cpu_sub_ = createSubscriber(topic::kCpu, &self::cpuCb, this);
  if (do_check_.radio_link) {
    rcin_sub_ = createSubscriber(topic::kRcInput, &self::rcInputCb, this);
  }
  rotor_liv_sub_ = createSubscriber(topic::kRotorLiv, &self::rotorLivCb, this);
  sampling_time_sub_ = createSubscriber(topic::kImuSamplingTime, &self::samplingTimeCb, this);
  odom_sub_ = createSubscriber(addThrotNS(topic::kOdometry), &self::odomCb, this);
  if (do_check_.gnss_fix) {
    gnss_sub_ = createSubscriber(topic::kGnss, &self::gnssCb, this);
  }
  mag_sub_ = createSubscriber(topic::kMagneticField, &self::magCb, this);
  mag_ref_sub_ = createSubscriber(topic::kMagRef, &self::magRefCb, this, ros2::qos::LatchedStateQoS());
  vibe_sub_ = createSubscriber(topic::kVibrationLevel, &self::vibrationLevelCb, this);

  if (do_check_.user_defined_condition) {
    user_health_sub_ = createSubscriber(topic::kUserDefinedHealthStatus, &self::userDefinedHealthStatusCb, this);
  }

  main_timer_ = createTimer(100ms, &self::publishHealth, this);
}

void HealthMonitorNode::getStaticRosParams()
{
  do_check_.realtime_compliance = getBoolParam("check_realtime_compliance");
  do_check_.battery_voltage = getBoolParam("check_battery_voltage");
  do_check_.cpu_temperature = getBoolParam("check_cpu_temperature");
  do_check_.radio_link = getBoolParam("check_radio_link");
  do_check_.rotor_links = getBoolParam("check_rotor_links");
  do_check_.attitude_level = getBoolParam("check_attitude_level");
  do_check_.gnss_fix = getBoolParam("check_gnss_fix", false);
  do_check_.position_stability = getBoolParam("check_position_stability");
  do_check_.horizontal_position_accuracy = getBoolParam("check_horizontal_position_accuracy");
  do_check_.vertical_position_accuracy = getBoolParam("check_vertical_position_accuracy");
  do_check_.attitude_accuracy = getBoolParam("check_attitude_accuracy");
  do_check_.heading_accuracy = getBoolParam("check_heading_accuracy");
  do_check_.mag_offset = getBoolParam("check_mag_offset");
  do_check_.mag_alignment = getBoolParam("check_mag_alignment");
  do_check_.vibration_level = getBoolParam("check_vibration_level");
  do_check_.user_defined_condition = getBoolParam("check_user_defined_condition");
}

std::unique_ptr<tobas_msgs::msg::VehicleHealth> HealthMonitorNode::createHealthMessage() const
{
  auto health = std::make_unique<tobas_msgs::msg::VehicleHealth>();
  health->header.stamp = now();
  health->ok = true;

  // Real-time compliance of the control thread.
  // Since this is a single FIFO-scheduled thread, checking only the IMU sampling interval is enough.
  // This must be checked because poor communication can slow node graph construction and degrade real-time behavior.
  if (do_check_.realtime_compliance) {
    if (sampling_time_) {
      constexpr auto kRTComplianceCheckTimeWindow = 1s;
      if (sampling_time_->header.stamp - t_last_rt_violation_ < kRTComplianceCheckTimeWindow) {
        health->realtime_compliance = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->realtime_compliance = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->realtime_compliance = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Branch by propulsion system type.
  switch (drone_->prop->type()) {
    case PropulsionSystem::kElectric: {
      const auto eprop = std::static_pointer_cast<ElectricPropulsionSystemConfig>(drone_->prop);

      // Battery voltage is above the threshold.
      if (do_check_.battery_voltage) {
        if (battery_) {
          if (!batt_voltage_ok_) {
            health->battery_voltage = tobas_msgs::msg::VehicleHealth::FAILED;
            health->ok = false;
          }
        }
        else {
          health->battery_voltage = tobas_msgs::msg::VehicleHealth::UNKNOWN;
          health->ok = false;
        }
      }
      else {
        health->battery_voltage = tobas_msgs::msg::VehicleHealth::IGNORED;
      }

      break;
    }
    case PropulsionSystem::kIce: {
      // Ignore unused item.
      health->battery_voltage = tobas_msgs::msg::VehicleHealth::IGNORED;

      break;
    }
    default: {
      TOBAS_ERROR("Invalid propulsion system type: ", static_cast<int>(drone_->prop->type()));
      break;
    }
  }

  // CPU temperature
  if (do_check_.cpu_temperature) {
    if (cpu_) {
      constexpr double kCPUTempThresh = 80.0;  // [degC]
      if (cpu_->temperature > kCPUTempThresh) {
        health->cpu_temperature = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->cpu_temperature = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->cpu_temperature = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Communication between RC transmitter and receiver
  if (do_check_.radio_link) {
    bool radio_link_alive = false;
    if (t_last_valid_rcin_) {
      constexpr auto kRadioLinkLostTimeThresh = 500ms;
      const auto age = health->header.stamp - *t_last_valid_rcin_;
      radio_link_alive = age <= kRadioLinkLostTimeThresh;
    }
    if (!radio_link_alive) {
      health->radio_link = tobas_msgs::msg::VehicleHealth::FAILED;
      health->ok = false;
    }
  }
  else {
    health->radio_link = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Rotor state
  if (do_check_.rotor_links) {
    if (rotor_liv_) {
      for (const auto& elem : rotor_liv_->data) {
        if (!elem.alive) {
          health->rotor_links = tobas_msgs::msg::VehicleHealth::FAILED;
          health->ok = false;
          break;
        }
      }
    }
    else {
      health->rotor_links = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->rotor_links = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Attitude angle
  if (do_check_.attitude_level && !arming_->data) {
    if (odom_) {
      constexpr double kAttitudeThresh = M_PI / 12;  // [rad]
      const auto [roll, pitch, _] = odom_->odom.odom.frame.M.getRPY();
      if (std::max(std::abs(roll), std::abs(pitch)) > kAttitudeThresh) {
        health->attitude_level = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->attitude_level = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->attitude_level = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // GNSS 3D fix
  if (do_check_.gnss_fix) {
    if (gnss_) {
      if (!gnss_fixed_) {
        health->gnss_fix = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->gnss_fix = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->gnss_fix = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Position drift
  if (do_check_.position_stability && !arming_->data) {
    if (odom_) {
      for (const auto& buf : pos_bufs_) {
        constexpr double kPosDriftThresh = 1.0;  // [m]
        if (!buf.isFilled() || buf.range() > kPosDriftThresh) {
          health->position_stability = tobas_msgs::msg::VehicleHealth::FAILED;
          health->ok = false;
          break;
        }
      }
    }
    else {
      health->position_stability = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->position_stability = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Horizontal position estimation accuracy
  if (do_check_.horizontal_position_accuracy) {
    if (odom_) {
      constexpr double kHorPosStddevThresh = 1.0;  // [m]
      const auto hor_pos_var = odom_->odom.position_covariance.diagonal().head<2>().maxCoeff();
      if (hor_pos_var > math::sqr(kHorPosStddevThresh)) {
        health->horizontal_position_accuracy = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->horizontal_position_accuracy = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->horizontal_position_accuracy = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Vertical position estimation accuracy
  if (do_check_.vertical_position_accuracy) {
    if (odom_) {
      constexpr double kVerPosStddevThresh = 2.0;  // [m]
      const auto ver_pos_var = odom_->odom.position_covariance(2, 2);
      if (ver_pos_var > math::sqr(kVerPosStddevThresh)) {
        health->vertical_position_accuracy = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->vertical_position_accuracy = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->vertical_position_accuracy = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Attitude estimation accuracy
  if (do_check_.attitude_accuracy) {
    if (odom_) {
      constexpr double kAttiStddevThresh = M_PI / 24;  // [rad]
      const auto atti_var = odom_->odom.orientation_covariance.diagonal().head<2>().maxCoeff();
      if (atti_var > math::sqr(kAttiStddevThresh)) {
        health->attitude_accuracy = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->attitude_accuracy = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->attitude_accuracy = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Heading estimation accuracy
  if (do_check_.heading_accuracy) {
    if (odom_) {
      constexpr double kHeadStddevThresh = M_PI / 12;  // [rad]
      const auto head_var = odom_->odom.orientation_covariance(2, 2);
      if (head_var > math::sqr(kHeadStddevThresh)) {
        health->heading_accuracy = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->heading_accuracy = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->heading_accuracy = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Magnetic field offset
  if (do_check_.mag_offset) {
    if (mag_) {
      constexpr double kMagLengthErrorThresh = 0.2;  // [-]
      if (std::abs(mag_B_lpf_.getValue().norm() - 1.0) > kMagLengthErrorThresh) {
        health->mag_offset = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->mag_offset = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->mag_offset = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Whether the magnetic field vector in the world frame matches the reference
  if (do_check_.mag_alignment) {
    if (mag_ && mag_ref_) {
      constexpr double kMagAlignErrorThresh = M_PI / 12;                       // [rad]
      const auto align_error = mag_W_lpf_.getValue().argument(mag_ref_->mag);  // [rad]
      if (align_error > kMagAlignErrorThresh) {
        health->mag_alignment = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->mag_alignment = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->mag_alignment = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Vibration level
  if (do_check_.vibration_level) {
    if (vibe_) {
      // Vibration levels below 30m/s/s are normally acceptable.
      // Ref: https://ardupilot.org/copter/docs/common-diagnosing-problems-using-logs.html#vibrations
      constexpr double kVibrationLevelThresh = 10.0;  // [m/s^2]
      if (vibe_->data.max() > kVibrationLevelThresh) {
        health->vibration_level = tobas_msgs::msg::VehicleHealth::FAILED;
        health->ok = false;
      }
    }
    else {
      health->vibration_level = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->vibration_level = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  // Custom check item
  if (do_check_.user_defined_condition) {
    if (user_health_) {
      health->user_defined_condition = user_health_->data;
      if (user_health_->data != tobas_msgs::msg::VehicleHealth::PASSED) {
        health->ok = false;
      }
    }
    else {
      health->user_defined_condition = tobas_msgs::msg::VehicleHealth::UNKNOWN;
      health->ok = false;
    }
  }
  else {
    health->user_defined_condition = tobas_msgs::msg::VehicleHealth::IGNORED;
  }

  return health;
}

void HealthMonitorNode::publishHealth()
{
  if (!drone_) {
    return;
  }

  if (!arming_) {
    return;
  }

  auto health = createHealthMessage();

  if (!arming_->data && !last_ok_ && health->ok) {
    TOBAS_INFO("The vehicle is ready to arm.");
  }
  last_ok_ = health->ok;

  health_pub_->publish(std::move(health));
}

void HealthMonitorNode::droneCb(const Drone::ConstSharedPtr& _drone)
{
  drone_ = _drone;
}

void HealthMonitorNode::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  // Clear `pos_bufs_` for position drift checks when disarmed.
  if (!arming_ || (arming_->data && !_arming->data)) {
    for (auto& buf : pos_bufs_) {
      buf.clear();
    }
  }

  arming_ = _arming;
}

void HealthMonitorNode::battCb(const tobas_msgs::msg::Battery::ConstSharedPtr& _battery)
{
  if (!drone_) {
    return;
  }

  const auto eprop = std::static_pointer_cast<ElectricPropulsionSystemConfig>(drone_->prop);
  if (!eprop) {
    return;
  }

  // Calculate voltage compensated for the drop caused by internal resistance.
  const auto voltage = _battery->voltage + eprop->battery.internal_resistance * _battery->current;

  // Start the voltage time windows at the first sample, even if the next sample crosses a threshold.
  const auto& cur_time = _battery->header.stamp;
  if (!battery_) {
    battery_ = _battery;
    batt_voltage_ok_ = voltage > eprop->battery.nominal_voltage;
    t_last_voltage_ok_ = cur_time;
    t_last_voltage_ng_ = cur_time;
    return;
  }

  // Update the latest battery state.
  battery_ = _battery;

  // Switch state robustly using hysteresis and a time window.
  if (batt_voltage_ok_) {
    // Update the last time the voltage was above the threshold.
    if (voltage > eprop->battery.sag_voltage) {
      t_last_voltage_ok_ = cur_time;
    }

    // Switch state if the voltage stays below the threshold for a fixed time.
    constexpr auto kBattVoltageDownTimeThresh = 10s;
    if (cur_time - t_last_voltage_ok_ > kBattVoltageDownTimeThresh) {
      batt_voltage_ok_ = false;
      t_last_voltage_ng_ = cur_time;
    }
  }
  else {
    // Update the last time the voltage was below the threshold.
    if (voltage < eprop->battery.nominal_voltage) {
      t_last_voltage_ng_ = cur_time;
    }

    // Switch state if the voltage stays above the threshold for a fixed time.
    // Usually the vehicle does not naturally recover from low voltage, so this transition should be conservative.
    constexpr auto kBattVoltageUpTimeThresh = 30s;
    if (cur_time - t_last_voltage_ng_ > kBattVoltageUpTimeThresh) {
      batt_voltage_ok_ = true;
      t_last_voltage_ok_ = cur_time;
    }
  }
}

void HealthMonitorNode::cpuCb(const tobas_msgs::msg::Cpu::ConstSharedPtr& _cpu)
{
  cpu_ = _cpu;
}

void HealthMonitorNode::rcInputCb(const tobas_msgs::RCInput::ConstSharedPtr& _rcin)
{
  if (_rcin->status == tobas_msgs::msg::RCInput::STATUS_OK) {
    t_last_valid_rcin_ = _rcin->header.stamp;
  }
  else if (_rcin->status == tobas_msgs::msg::RCInput::STATUS_FAILSAFE) {
    // An explicit receiver fail-safe bypasses the link timeout.
    // Publish immediately so a valid frame arriving before the next periodic check cannot mask the failure.
    t_last_valid_rcin_.reset();
    publishHealth();
  }
}

void HealthMonitorNode::rotorLivCb(const tobas_msgs::msg::RotorLivelinessArray::ConstSharedPtr& _rotor_liv)
{
  rotor_liv_ = _rotor_liv;
}

void HealthMonitorNode::samplingTimeCb(const tobas_msgs::msg::Latency::ConstSharedPtr& _sampling_time)
{
  // Check message time difference.
  constexpr auto kImuSamplingTimeThresh = 5ms;
  if (_sampling_time->data > kImuSamplingTimeThresh) {
    t_last_rt_violation_ = rclcpp::Time(_sampling_time->header.stamp, get_clock()->get_clock_type());
  }

  sampling_time_ = _sampling_time;
}

void HealthMonitorNode::odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _odom)
{
  // Store position history while the vehicle is not armed.
  if (arming_ && !arming_->data) {
    const auto stamp = ros2::chronoFromRosTime(_odom->header.stamp);
    for (size_t i = 0; i < 3; ++i) {
      pos_bufs_[i].add(stamp, _odom->odom.odom.frame.p(i));
    }
  }

  odom_ = _odom;
}

void HealthMonitorNode::gnssCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss)
{
  constexpr auto kGnssFixLossTimeThresh = 1s;
  constexpr auto kGnssFixRecoveryTimeThresh = 3s;
  const auto fix_available = (_gnss->fix_type >= tobas_msgs::msg::Gnss::FIX_3D);
  const auto& cur_time = _gnss->header.stamp;

  // Require the full recovery interval even if the first sample already has a 3D fix.
  if (!gnss_) {
    t_last_gnss_no_fix_ = cur_time;
  }

  gnss_ = _gnss;

  if (gnss_fixed_) {
    if (fix_available) {
      t_last_gnss_fix_ = cur_time;
    }
    else if (cur_time - t_last_gnss_fix_ > kGnssFixLossTimeThresh) {
      gnss_fixed_ = false;
      t_last_gnss_no_fix_ = cur_time;
    }
  }
  else {
    if (!fix_available) {
      t_last_gnss_no_fix_ = cur_time;
    }
    else if (cur_time - t_last_gnss_no_fix_ > kGnssFixRecoveryTimeThresh) {
      gnss_fixed_ = true;
      t_last_gnss_fix_ = cur_time;
    }
  }
}

void HealthMonitorNode::magCb(const tobas_msgs::MagneticField::ConstSharedPtr& _mag)
{
  if (!odom_) {
    return;
  }

  const auto& mag_B = _mag->mag;

  // Magnetic field vector in the world frame, ideally an invariant vector.
  // Convert to the world frame before passing through the LPF to avoid attitude-magnetic-field time offset.
  const auto mag_W = odom_->odom.odom.frame.M * mag_B;

  if (!mag_) {
    mag_B_lpf_.setValue(mag_B);
    mag_W_lpf_.setValue(mag_W);

    mag_ = _mag;
    return;
  }

  const auto dt = (_mag->header.stamp - mag_->header.stamp).seconds();
  mag_ = _mag;

  mag_B_lpf_.update(mag_B, dt);
  mag_W_lpf_.update(mag_W, dt);
}

void HealthMonitorNode::magRefCb(const tobas_msgs::MagneticField::ConstSharedPtr& _mag_ref)
{
  mag_ref_ = _mag_ref;
}

void HealthMonitorNode::vibrationLevelCb(const tobas_msgs::VibrationLevel::ConstSharedPtr& _vibe)
{
  vibe_ = _vibe;
}

void HealthMonitorNode::userDefinedHealthStatusCb(
  const tobas_msgs::msg::UserDefinedHealthStatus::ConstSharedPtr& _user_health)
{
  user_health_ = _user_health;
}
}  // namespace tobas

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::HealthMonitorNode)
