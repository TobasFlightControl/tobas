// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <expected>
#include <optional>
#include <string>
#include <vector>

#include <QString>
#include <rclcpp/context.hpp>
#include <rclcpp/node.hpp>

#include <tobas_ros2_tools/async_node_manager.hpp>

namespace tobas::gui::gcs
{
/** Manage the GCS node used to communicate with a flight controller or local simulation. */
class RemoteNodeManager
{
public:
  explicit RemoteNodeManager(int _argc, char* _argv[]);

  /** Select the interface for the current route and start the node in the vehicle domain. */
  std::expected<void, QString> start(const QString& _address);

  /** Get the node after a successful start and before shutdown. */
  rclcpp::Node::SharedPtr node();

  /** Stop the executor and release the node and its ROS context. */
  void shutdown();

private:
  std::vector<std::string> ros_args_;
  std::optional<ros2::AsyncNodeManager> node_manager_;

  rclcpp::Context::SharedPtr createContext() const;
};
}  // namespace tobas::gui::gcs
