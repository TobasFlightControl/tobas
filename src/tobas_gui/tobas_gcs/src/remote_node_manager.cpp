// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_gcs/remote_node_manager.hpp"

#include <QByteArray>
#include <QDebug>
#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>
#include <QProcess>
#include <rclcpp/init_options.hpp>

#include <tobas_constants/ros.hpp>
#include <tobas_cyclonedds_config/cyclonedds_config.hpp>

namespace tobas::gui::gcs
{
namespace
{
std::expected<QString, QString> routeInterface(const QString& _address)
{
  // Query the current route on each connection so Cyclone DDS follows network changes.
  const auto error = QString("Could not determine the network interface for %1.").arg(_address);
  QProcess route;
  route.start("ip", { "-j", "-4", "route", "get", _address });
  if (!route.waitForFinished()) {
    return std::unexpected(error + '\n' + route.errorString());
  }
  if (route.exitStatus() != QProcess::NormalExit || route.exitCode() != 0) {
    return std::unexpected(error + '\n' + QString::fromLocal8Bit(route.readAllStandardError()).trimmed());
  }

  // The first route in the JSON array identifies the outgoing interface in its `dev` field.
  const auto routes = QJsonDocument::fromJson(route.readAllStandardOutput()).array();
  const auto interface = routes.at(0).toObject().value("dev").toString();
  if (interface.isEmpty()) {
    return std::unexpected(error);
  }
  return interface;
}
}  // namespace

RemoteNodeManager::RemoteNodeManager(int _argc, char* _argv[]) : ros_args_(_argv, _argv + _argc)
{
}

std::expected<void, QString> RemoteNodeManager::start(const QString& _address)
{
  // Find the interface Linux uses to reach the selected FC or local simulation.
  const auto interface = routeInterface(_address);
  if (!interface) {
    return std::unexpected(interface.error());
  }

  // Configure Cyclone DDS to advertise this interface's address in the vehicle domain.
  cyclonedds::Data dds_data;
  dds_data.domain_id = comm::kDomainId;
  dds_data.interfaces.emplace_back(interface->toStdString());
  const auto dds_uri = QByteArray::fromStdString(cyclonedds::exportText(dds_data));

  // Set the interface and discovery peer before ROS initializes the context and creates the first node.
  if (!::qputenv("CYCLONEDDS_URI", dds_uri) || !::qputenv("ROS_STATIC_PEERS", _address.toUtf8())) {
    return std::unexpected(QString("Could not set the ROS environment for %1.").arg(_address));
  }

  // Use a separate ROS context for vehicle communication so the local GCS node stays in its own domain.
  qInfo().nospace() << "Connecting to " << _address << " via " << *interface << '.';
  node_manager_.emplace(createContext(), "gcs_remote_interface");

  return {};
}

rclcpp::Node::SharedPtr RemoteNodeManager::node()
{
  return node_manager_.value().node();
}

void RemoteNodeManager::shutdown()
{
  node_manager_.reset();
}

rclcpp::Context::SharedPtr RemoteNodeManager::createContext() const
{
  // Rebuild argv from the saved arguments so each connection uses the same ROS remappings.
  std::vector<const char*> ros_argv;
  ros_argv.reserve(ros_args_.size());
  for (const auto& arg : ros_args_) {
    ros_argv.push_back(arg.c_str());
  }

  // Use the vehicle domain and leave signal handling and logging initialization to the local GCS context.
  rclcpp::InitOptions context_options;
  context_options.shutdown_on_signal = false;
  context_options.auto_initialize_logging(false);
  context_options.set_domain_id(comm::kDomainId);

  // Create a fresh context so the remote node uses the interface and peer selected for this connection.
  const auto context = std::make_shared<rclcpp::Context>();
  context->init(static_cast<int>(ros_argv.size()), ros_argv.data(), context_options);

  return context;
}
}  // namespace tobas::gui::gcs
