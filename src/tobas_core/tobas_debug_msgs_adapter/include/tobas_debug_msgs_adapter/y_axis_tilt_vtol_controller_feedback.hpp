// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <rclcpp/type_adapter.hpp>

#include <tobas_eigen_msgs_adapter/core.hpp>

#include <tobas_debug_msgs/msg/y_axis_tilt_vtol_controller_feedback.hpp>

namespace tobas_debug_msgs
{
struct YAxisTiltVtolControllerFeedback
{
  std_msgs::msg::Header header;
  Eigen::Vector5d wrench_sp;
  Eigen::Vector5d wrench;

  using SharedPtr = std::shared_ptr<YAxisTiltVtolControllerFeedback>;
  using ConstSharedPtr = std::shared_ptr<const YAxisTiltVtolControllerFeedback>;
  using UniquePtr = std::unique_ptr<YAxisTiltVtolControllerFeedback>;
  using ConstUniquePtr = std::unique_ptr<const YAxisTiltVtolControllerFeedback>;
};
}  // namespace tobas_debug_msgs

template <>
struct rclcpp::
  TypeAdapter<tobas_debug_msgs::YAxisTiltVtolControllerFeedback, tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback>
{
  using is_specialized = std::true_type;
  using custom_type = tobas_debug_msgs::YAxisTiltVtolControllerFeedback;
  using ros_message_type = tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback;

  static void convert_to_ros_message(const custom_type& _src, ros_message_type& _dst)
  {
    _dst.header = _src.header;
    tobas_eigen_msgs::Vector5dAdapter::convert_to_ros_message(_src.wrench_sp, _dst.wrench_sp);
    tobas_eigen_msgs::Vector5dAdapter::convert_to_ros_message(_src.wrench, _dst.wrench);
  }

  static void convert_to_custom(const ros_message_type& _src, custom_type& _dst)
  {
    _dst.header = _src.header;
    tobas_eigen_msgs::Vector5dAdapter::convert_to_custom(_src.wrench_sp, _dst.wrench_sp);
    tobas_eigen_msgs::Vector5dAdapter::convert_to_custom(_src.wrench, _dst.wrench);
  }
};

namespace tobas_debug_msgs
{
using YAxisTiltVtolControllerFeedbackAdapter = rclcpp::
  TypeAdapter<tobas_debug_msgs::YAxisTiltVtolControllerFeedback, tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback>;
}  // namespace tobas_debug_msgs

RCLCPP_USING_CUSTOM_TYPE_AS_ROS_MESSAGE_TYPE(
  tobas_debug_msgs::YAxisTiltVtolControllerFeedback,
  tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback);
