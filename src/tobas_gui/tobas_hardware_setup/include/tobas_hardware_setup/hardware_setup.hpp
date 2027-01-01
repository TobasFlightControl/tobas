// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <string>

#include <QString>
#include <rclcpp/node.hpp>

#include <tobas_drone_core/drone.hpp>
#include <tobas_kdl/tree.hpp>
#include <tobas_qt_tools/widgets/vertical_tab_widget.hpp>
#include <tobas_rqt_bridge/bridge.hpp>

#include "./base.hpp"

namespace tobas::gui::hws
{
class HardwareSetupWidget : public qt::VerticalTabWidget
{
public:
  explicit HardwareSetupWidget(const rqt::RosQtBridge& _bridge, const kdl::Tree& _tree, const Drone& _drone);

  void reset();
  void updateInternalDataStructures();
  void setProjectPath(const QString& _proj_path);
  void initializeRosInterfaces(const rclcpp::Node::SharedPtr& _node, const std::string& _ns, bool _simulation);
  void clearRosInterfaces();

private:
  void addSetupTab(BaseWidget* _content, const QString& _tab_label);

  BaseWidget* getWidget(int _index);
  const BaseWidget* getWidget(int _index) const;
};
}  // namespace tobas::gui::hws
