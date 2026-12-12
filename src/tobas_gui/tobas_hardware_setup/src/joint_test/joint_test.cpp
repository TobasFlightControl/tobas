// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_setup/joint_test/joint_test.hpp"

#include <QVBoxLayout>

#include <tobas_qt_tools/message.hpp>
#include <tobas_qt_tools/widgets/description_widget.hpp>

#include "tobas_hardware_setup/constants.hpp"

namespace tobas::gui::hws
{
JointTestWidget::JointTestWidget(const rqt::RosQtBridge& _bridge, const kdl::Tree& _tree, const Drone& _drone)
  : tree_(_tree), drone_(_drone)
{
  const auto instruction = new qt::DescriptionWidget(
    "1. Click 'Start' to start the joint test.\n"
    "2. For each channel, confirm that the position, velocity, or effort is correctly following the command.\n"
    "3. If any joint does not behave as expected, please review the UADF or Setup Assistant settings.\n"
    "4. Click 'Stop' to stop the joint test.\n");

  start_stop_button_ = new qt::ToggleButton("Start", "Stop");
  start_stop_button_->setFixedSize(kButtonWidth, kButtonHeight);

  zero_button_ = new QPushButton("Zero");
  zero_button_->setFixedSize(kButtonWidth, kButtonHeight);

  home_button_ = new QPushButton("Home");
  home_button_->setFixedSize(kButtonWidth, kButtonHeight);

  commands_publisher_ = new JointCommandsPublisherWidget(_tree, _drone);

  // Layout
  const auto cols = new QHBoxLayout();
  cols->addWidget(start_stop_button_);
  cols->addStretch(1);
  cols->addWidget(zero_button_);
  cols->addWidget(home_button_);

  const auto rows = new QVBoxLayout(this);
  rows->addWidget(instruction);
  rows->addLayout(cols);
  rows->addWidget(commands_publisher_);

  // Connection
  connect(start_stop_button_, &qt::ToggleButton::checked, this, &self::onStartButtonClicked);
  connect(start_stop_button_, &qt::ToggleButton::unchecked, this, &self::onStopButtonClicked);
  connect(zero_button_, &QPushButton::clicked, this, &self::onZeroButtonClicked);
  connect(home_button_, &QPushButton::clicked, this, &self::onHomeButtonClicked);
  connect(&_bridge, &rqt::RosQtBridge::armingReceived, this, &self::armingCb, Qt::QueuedConnection);

  updateActionAvailability();
}

const char* JointTestWidget::title() const
{
  return "Test Servo Joints";
}

void JointTestWidget::reset()
{
  commands_publisher_->stop();

  running_ = false;
  arming_.reset();

  updateActionAvailability();
}

void JointTestWidget::updateInternalDataStructures()
{
  commands_publisher_->updateInternalDataStructures();
}

void JointTestWidget::initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool)
{
  commands_publisher_->initializeRosInterfaces(std::move(_node), _ns);
  ros_initialized_ = true;
}

void JointTestWidget::clearRosInterfaces()
{
  commands_publisher_->clearRosInterfaces();
  ros_initialized_ = false;
}

int JointTestWidget::numRegisteredChannels() const
{
  return commands_publisher_->numRegisteredChannels();
}

void JointTestWidget::updateActionAvailability()
{
  const auto disarmed = arming_ && !arming_->data;

  start_stop_button_->setChecked(running_);
  start_stop_button_->setEnabled(numRegisteredChannels() > 0 && (running_ || (ros_initialized_ && disarmed)));

  const auto ctrl_buttons_enabled = ros_initialized_ && running_ && disarmed;
  zero_button_->setEnabled(ctrl_buttons_enabled);
  home_button_->setEnabled(ctrl_buttons_enabled);
}

void JointTestWidget::onStartButtonClicked()
{
  commands_publisher_->start();

  running_ = true;
  updateActionAvailability();

  qt::qInfoBox(this, "Joint test started.");
}

void JointTestWidget::onStopButtonClicked()
{
  commands_publisher_->setHome();

  reset();

  qt::qInfoBox(this, "Joint test stopped.");
}

void JointTestWidget::onZeroButtonClicked()
{
  commands_publisher_->setZero();
}

void JointTestWidget::onHomeButtonClicked()
{
  commands_publisher_->setHome();
}

void JointTestWidget::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  arming_ = _arming;

  updateActionAvailability();
}
}  // namespace tobas::gui::hws
