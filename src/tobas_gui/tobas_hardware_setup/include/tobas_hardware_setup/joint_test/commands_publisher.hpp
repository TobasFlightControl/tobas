// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <QTimer>
#include <QVBoxLayout>
#include <QWidget>

#include <tobas_drone_core/drone.hpp>
#include <tobas_kdl/tree.hpp>
#include <tobas_kdl/tree_joint_parser.hpp>
#include <tobas_math/definitions.hpp>
#include <tobas_qt_tools/widgets/scroll_area.hpp>
#include <tobas_qt_tools/widgets/slider_display.hpp>
#include <tobas_ros2_tools/register.hpp>

#include <tobas_msgs/msg/joint_command_array.hpp>

namespace tobas::gui::hws
{
class JointCommandsPublisherWidget : public qt::ScrollArea
{
  Q_OBJECT

  using self = JointCommandsPublisherWidget;

public:
  explicit JointCommandsPublisherWidget(const kdl::Tree& _tree, const Drone& _drone);

  void updateInternalDataStructures();
  void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns);
  void clearRosInterfaces();

  void start();
  void stop();

  void setZero();
  void setHome();

  size_t numRegisteredChannels() const;

private:
  rclcpp::Node::SharedPtr node_;
  const kdl::Tree& tree_;
  const Drone& drone_;

  kdl::TreeJointParser joint_parser_;

  std::map<std::string, qt::DoubleSliderDisplay*> commanders_;
  QVBoxLayout* rows_;

  ros2::PublisherPtr<tobas_msgs::msg::JointCommandArray> pos_pub_;
  ros2::PublisherPtr<tobas_msgs::msg::JointCommandArray> vel_pub_;
  ros2::PublisherPtr<tobas_msgs::msg::JointCommandArray> eff_pub_;

  QTimer publish_timer_;

  void publishCurrentValues();

  void publishTimerCb();

private Q_SLOTS:
  void onValueChanged();
};
}  // namespace tobas::gui::hws
