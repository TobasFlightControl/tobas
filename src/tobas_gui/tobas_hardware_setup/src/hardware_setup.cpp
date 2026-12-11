// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_setup/hardware_setup.hpp"

#include <QLabel>
#include <QVBoxLayout>

#include <tobas_gui_common/constants.hpp>
#include <tobas_qt_tools/font.hpp>
#include <tobas_qt_tools/widgets/widget.hpp>

#include "tobas_hardware_setup/accel_calibration/accel_calibration.hpp"
#include "tobas_hardware_setup/joint_test/joint_test.hpp"
#include "tobas_hardware_setup/mag_calibration/mag_calibration.hpp"
#include "tobas_hardware_setup/rcin_calibration/rcin_calibration.hpp"
#include "tobas_hardware_setup/rotor_test/rotor_test.hpp"
#include "tobas_hardware_setup/rtk_settings/rtk_settings.hpp"

namespace tobas::gui::hws
{
HardwareSetupWidget::HardwareSetupWidget(const rqt::RosQtBridge& _bridge, const kdl::Tree& _tree, const Drone& _drone)
{
  setTabSize(32, 64);
  enableWheelEvent(false);

  addSetupTab(new AccelCalibrationWidget(_bridge), "Accel Calib");
  addSetupTab(new MagCalibrationWidget(_bridge), "Compass Calib");
  addSetupTab(new RCInputCalibrationWidget(_bridge, _drone), "Radio Calib");
  addSetupTab(new RtkSettingsWidget(_bridge), "GNSS / RTK");
  addSetupTab(new RotorTestWidget(_bridge, _drone), "Rotor Test");
  addSetupTab(new JointTestWidget(_bridge, _tree, _drone), "Joint Test");
}

void HardwareSetupWidget::reset()
{
  for (int i = 0; i < count(); ++i) {
    getWidget(i)->reset();
  }
}

void HardwareSetupWidget::updateInternalDataStructures()
{
  for (int i = 0; i < count(); ++i) {
    getWidget(i)->updateInternalDataStructures();
  }
}

void HardwareSetupWidget::setProjectPath(const QString& _proj_path)
{
  for (int i = 0; i < count(); ++i) {
    getWidget(i)->setProjectPath(_proj_path);
  }
}

void HardwareSetupWidget::initializeRosInterfaces(
  const rclcpp::Node::SharedPtr& _node,
  const std::string& _ns,
  bool _simulation)
{
  for (int i = 0; i < count(); ++i) {
    getWidget(i)->initializeRosInterfaces(_node, _ns, _simulation);
  }
}

void HardwareSetupWidget::clearRosInterfaces()
{
  for (int i = 0; i < count(); ++i) {
    getWidget(i)->clearRosInterfaces();
  }
}

void HardwareSetupWidget::addSetupTab(BaseWidget* _content, const QString& _tab_label)
{
  const auto page = new qt::Widget();
  page->setAutoFillBackground(true);

  const auto title = new QLabel(_content->title());
  title->setFont(qt::makeFont(cmn::kTitlePointSize, QFont::Bold));

  _content->layout()->setContentsMargins(0, 0, 0, 0);

  const auto rows = new QVBoxLayout(page);
  rows->addWidget(title, 0, Qt::AlignTop);
  rows->addSpacing(16);
  rows->addWidget(_content, 1);

  addTab(page, _tab_label);
}

BaseWidget* HardwareSetupWidget::getWidget(int _index)
{
  return widget(_index)->findChild<BaseWidget*>("", Qt::FindDirectChildrenOnly);
}

const BaseWidget* HardwareSetupWidget::getWidget(int _index) const
{
  return widget(_index)->findChild<BaseWidget*>("", Qt::FindDirectChildrenOnly);
}
}  // namespace tobas::gui::hws
