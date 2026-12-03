// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_common/ism330dlc_driver_node.hpp"

#include <chrono>
#include <memory>
#include <utility>

#include <tobas_constants/imu.hpp>
#include <tobas_constants/ros.hpp>
#include <tobas_real_common/ros_interface.hpp>
#include <tobas_time_tools/util.hpp>

#include "tobas_hardware_common/constants.hpp"

using namespace std::chrono_literals;

namespace tobas::hardware
{
ISM330DLCDriverNode::ISM330DLCDriverNode(
  const std::string& _name,
  const std::string& _spi_device,
  const kdl::Rotation& _sensor_to_body,
  const rclcpp::NodeOptions& _options)
  : super(_name, nodeOptions_Default(_options))
  , spi_device_(_spi_device)
  , sensor_to_body_(_sensor_to_body)
  , sampling_time_pub_(this)
{
  prev_gyro_raw_.setZero();

  acc_lpf_.setValue(kdl::Vector::Zero());
  gyro_lpf_.setValue(kdl::Vector::Zero());
  dgyro_lpf_.setValue(kdl::Vector::Zero());

  if (!initialize()) {
    initialize_timer_ = createWallTimer(kRetryInitializationInterval, &self::initializeTimerCb, this);
  }
}

bool ISM330DLCDriverNode::initializeImuDriver()
{
  if (!imu_.initialize(spi_device_.c_str())) {
    TOBAS_ERROR("Failed to initialize IMU.");
    return false;
  }

  if (!imu_.setAccelOutputDataRate(stm::ISM330DLC::odr_xl_t::ODR_XL_833HZ)) {
    TOBAS_ERROR("Failed to set accelerometer output data rate.");
    return false;
  }

  if (!imu_.setGyroOutputDataRate(stm::ISM330DLC::odr_g_t::ODR_G_833HZ)) {
    TOBAS_ERROR("Failed to set gyroscope output data rate.");
    return false;
  }

  // Use a larger scale to prevent accelerometer saturation.
  // Resolution is not an issue because the sensor's intrinsic noise is larger than the quantization error.
  if (!imu_.setAccelFullScale(stm::ISM330DLC::fs_xl_t::FS_XL_16G)) {
    TOBAS_ERROR("Failed to set accelerometer full scale.");
    return false;
  }

  if (!imu_.setGyroFullScale(stm::ISM330DLC::fs_g_t::FS_G_1000DPS)) {
    TOBAS_ERROR("Failed to set gyroscope full scale.");
    return false;
  }

  return true;
}

void ISM330DLCDriverNode::configureImuLowPassFilterCb(
  const tobas_msgs::srv::ConfigureImuLowPassFilter::Request::ConstSharedPtr& _req,
  const tobas_msgs::srv::ConfigureImuLowPassFilter::Response::SharedPtr& _res)
{
  acc_lpf_.setCutoffFrequency(_req->accel_cutoff);
  gyro_lpf_.setCutoffFrequency(_req->gyro_cutoff);
  dgyro_lpf_.setCutoffFrequency(_req->dgyro_cutoff);

  lpf_initialized_ = true;

  _res->success = true;
  _res->message.clear();
}

bool ISM330DLCDriverNode::initialize()
{
  if (!initializeImuDriver()) {
    return false;
  }

  imu_raw_pub_ = createPublisher<tobas_msgs::Imu>(real::topic::kImuRaw);
  imu_filt_pub_ = createPublisher<tobas_msgs::Imu>(real::topic::kImuFilt);

  config_ss_ = createService<tobas_msgs::srv::ConfigureImuLowPassFilter>(
    service::kConfigureImuLowPassFilter, &self::configureImuLowPassFilterCb, this);

  main_timer_ = createWallTimer(tim::periodFromFrequency<kImuSamplingRate>(), &self::mainTimerCb, this);

  t_prev_ = now();
  return true;
}

void ISM330DLCDriverNode::initializeTimerCb()
{
  if (initialize()) {
    initialize_timer_->cancel();
  }
}

void ISM330DLCDriverNode::mainTimerCb()
{
  // Get current time.
  const auto cur_time = now();

  // Read IMU data.
  if (!imu_.readImu(acc_raw_.x(), acc_raw_.y(), acc_raw_.z(), gyro_raw_.x(), gyro_raw_.y(), gyro_raw_.z())) {
    TOBAS_FATAL("Failed to read IMU.");
    return;
  }

  // Rotate measurements into the body frame before differentiation and filtering.
  acc_raw_ = sensor_to_body_ * acc_raw_;
  gyro_raw_ = sensor_to_body_ * gyro_raw_;

  // Compute time difference.
  const auto dt = (cur_time - t_prev_).seconds();  // [s]
  t_prev_ = cur_time;

  // Compute D-Gyro.
  const auto dgyro_raw = (gyro_raw_ - prev_gyro_raw_) / dt;
  prev_gyro_raw_ = gyro_raw_;

  // Publish raw IMU message.
  auto imu_raw = std::make_unique<tobas_msgs::Imu>();
  imu_raw->header.stamp = cur_time;
  imu_raw->accel = acc_raw_;
  imu_raw->gyro = gyro_raw_;
  imu_raw->dgyro = dgyro_raw;
  imu_raw_pub_->publish(std::move(imu_raw));

  if (lpf_initialized_) {
    // Filter IMU data.
    acc_lpf_.update(acc_raw_, dt);
    gyro_lpf_.update(gyro_raw_, dt);
    dgyro_lpf_.update(dgyro_raw, dt);

    // Publish filtered IMU message.
    auto imu_filt = std::make_unique<tobas_msgs::Imu>();
    imu_filt->header.stamp = cur_time;
    imu_filt->accel = acc_lpf_.getValue();
    imu_filt->gyro = gyro_lpf_.getValue();
    imu_filt->dgyro = dgyro_lpf_.getValue();
    imu_filt_pub_->publish(std::move(imu_filt));
  }

  // Publish sampling time.
  sampling_time_pub_.publish(cur_time);
}
}  // namespace tobas::hardware
