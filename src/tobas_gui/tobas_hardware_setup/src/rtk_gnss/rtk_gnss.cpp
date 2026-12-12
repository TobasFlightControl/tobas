// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_setup/rtk_gnss/rtk_gnss.hpp"

#include <QHBoxLayout>
#include <QVBoxLayout>

#include <tobas_qt_tools/widgets/description_widget.hpp>

#include "tobas_hardware_setup/rtk_gnss/rtcm_status_viewer.hpp"
#include "tobas_hardware_setup/rtk_gnss/rtk_config.hpp"

namespace tobas::gui::hws
{
RtkGnssWidget::RtkGnssWidget(const rqt::RosQtBridge& _bridge)
  : config_(new RtkConfigWidget(_bridge)), status_viewer_(new RtcmStatusViewer(_bridge))
{
  const auto description = new qt::DescriptionWidget(
    "1. Connect to the aircraft and click 'Read Settings' to load its NTRIP configuration.\n"
    "2. Enter the caster settings and click 'Save & Apply' while the aircraft is disarmed.\n"
    "3. After the aircraft acquires a GNSS fix, use 'RTCM Status' to check which corrections the receiver is using.\n");

  const auto cols = new QHBoxLayout();
  cols->setSpacing(24);
  cols->addWidget(config_, 0, Qt::AlignTop);
  cols->addWidget(status_viewer_, 1);

  const auto rows = new QVBoxLayout(this);
  rows->setContentsMargins(0, 0, 0, 0);
  rows->addWidget(description, 0);
  rows->addLayout(cols, 1);
}

const char* RtkGnssWidget::title() const
{
  return "RTK-GNSS";
}

void RtkGnssWidget::reset()
{
  config_->reset();
  status_viewer_->reset();
}

void RtkGnssWidget::updateInternalDataStructures()
{
}

void RtkGnssWidget::initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation)
{
  config_->initializeRosInterfaces(_node, _ns, _simulation);
  status_viewer_->setConnected(!_simulation);
}

void RtkGnssWidget::clearRosInterfaces()
{
  config_->clearRosInterfaces();
  status_viewer_->setConnected(false);
}
}  // namespace tobas::gui::hws
