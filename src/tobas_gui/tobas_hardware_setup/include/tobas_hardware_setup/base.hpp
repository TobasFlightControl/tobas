// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <string>

#include <QString>
#include <rclcpp/node.hpp>

#include <tobas_qt_tools/widgets/widget.hpp>

namespace tobas::gui::hws
{
class BaseWidget : public qt::Widget
{
  Q_OBJECT

public:
  /** Title displayed at the top of the page. */
  virtual const char* title() const = 0;

  /** Initialize the widget without changing the robot structure. */
  virtual void reset() = 0;

  virtual void updateInternalDataStructures() = 0;

  virtual void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation) = 0;

  virtual void clearRosInterfaces() = 0;

  virtual void setProjectPath(const QString&)
  {
  }
};
}  // namespace tobas::gui::hws
