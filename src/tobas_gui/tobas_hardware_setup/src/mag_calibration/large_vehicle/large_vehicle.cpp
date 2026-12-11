// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_setup/mag_calibration/large_vehicle/large_vehicle.hpp"

#include <QVBoxLayout>

#include <tobas_qt_tools/message.hpp>
#include <tobas_qt_tools/thread.hpp>
#include <tobas_qt_tools/widgets/description_widget.hpp>
#include <tobas_qt_tools/widgets/wait_spinner.hpp>

#include "tobas_hardware_setup/constants.hpp"

namespace tobas::gui::hws
{
LargeVehicleMagCalibWidget::LargeVehicleMagCalibWidget(const rqt::RosQtBridge& _bridge) : thread_(_bridge)
{
  const auto instruction = new qt::DescriptionWidget(
    "1. Make sure the GNSS receiver has a 3D fix. "
    "This is required to obtain the reference geomagnetic field.\n"
    "2. Place the vehicle on a level surface.\n"
    "3. Point the front of the flight controller as precisely as possible toward true north.\n"
    "4. Click 'Start'. Calibration will complete in a few seconds.\n"
    "5. Check that the heading indicator and the heading of the arrow on the map are stable "
    "and match the orientation of the vehicle when turning it e.g. to the cardinal directions.\n");

  start_button_ = new QPushButton("Start");
  start_button_->setFixedSize(kButtonWidth, kButtonHeight);

  // Layout
  const auto rows = new QVBoxLayout(this);
  rows->addWidget(instruction);
  rows->addWidget(start_button_);
  rows->addStretch(1);

  // Connection
  connect(start_button_, &QPushButton::clicked, this, &self::onStartButtonClicked);
  connect(&_bridge, &rqt::RosQtBridge::armingReceived, this, &self::armingCb, Qt::QueuedConnection);
}

void LargeVehicleMagCalibWidget::reset()
{
  start_button_->setEnabled(ros_initialized_ && !simulation_);
  thread_.reset();
  arming_.reset();
}

void LargeVehicleMagCalibWidget::initializeRosInterfaces(
  rclcpp::Node::SharedPtr _node,
  const std::string& _ns,
  bool _simulation)
{
  thread_.initializeRosInterfaces(std::move(_node), _ns);
  start_button_->setEnabled(!_simulation);

  ros_initialized_ = true;
  simulation_ = _simulation;
}

void LargeVehicleMagCalibWidget::clearRosInterfaces()
{
  thread_.clearRosInterfaces();

  ros_initialized_ = false;
}

void LargeVehicleMagCalibWidget::onStartButtonClicked()
{
  // Confirm that the vehicle is not armed.
  if (!arming_) {
    qt::qWarnBox(this, "This operation cannot be performed because the arming status has not been received yet.");
    return;
  }
  if (arming_->data) {
    qt::qWarnBox(this, "This operation cannot be performed while the vehicle is armed.");
    return;
  }

  qt::WaitSpinnerWidget spinner(Qt::WindowModal, this);
  spinner.start();
  const auto [success, message] = qt::startThreadAndWait(thread_, &LargeVehicleMagCalibThread::finished);
  spinner.stop();

  if (success) {
    qt::qInfoBox(this, "Magnetometer calibration finished successfully. Please restart the flight controller.");
  }
  else {
    qt::qErrorBox(this, message);
  }
}

void LargeVehicleMagCalibWidget::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  arming_ = _arming;
}
}  // namespace tobas::gui::hws
