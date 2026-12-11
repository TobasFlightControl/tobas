// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>

#include <QPushButton>
#include <QString>
#include <QTimer>

#include <tobas_drone_core/drone.hpp>
#include <tobas_drone_core/propulsion_system/electric_propulsion_system/electric_propulsion_system.hpp>
#include <tobas_gui_common/project_paths.hpp>
#include <tobas_path_tools/join.hpp>
#include <tobas_qt_tools/widgets/toggle_button.hpp>
#include <tobas_ros2_tools/register.hpp>
#include <tobas_rqt_bridge/bridge.hpp>
#include <tobas_rqt_tools/sync_service_client.hpp>

#include <tobas_constants/hardware.hpp>
#include <tobas_dparam_client/dparam_client.hpp>

#include <tobas_dparam_msgs/srv/get_params.hpp>
#include <tobas_msgs/msg/arming.hpp>
#include <tobas_msgs/msg/rotor_speed_array.hpp>
#include <tobas_msgs/msg/rotor_state_array.hpp>

#include "../base.hpp"
#include "./rotor_widget.hpp"

namespace tobas::gui::hws
{
class RotorTestWidget : public BaseWidget
{
  Q_OBJECT

  using self = RotorTestWidget;

public:
  explicit RotorTestWidget(const rqt::RosQtBridge& _bridge, const Drone& _drone);

  const char* title() const override;
  void reset() override;
  void updateInternalDataStructures() override;
  void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation) override;
  void clearRosInterfaces() override;
  void setProjectPath(const QString& _proj_path) override;

  int numRegisteredChannels() const;

private:
  rclcpp::Node::SharedPtr node_;
  const rqt::RosQtBridge& bridge_;
  const Drone& drone_;
  ElectricPropulsionSystemConfig::ConstSharedPtr eprop_;
  cmn::ProjectPaths proj_paths_;

  qt::ToggleButton* start_stop_button_;
  QPushButton* save_button_;

  std::array<bool, kMaxDshotChannels> registered_{};
  std::array<RotorWidget*, kMaxDshotChannels> rotor_widgets_;

  bool running_ = false;
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;

  ros2::PublisherPtr<tobas_msgs::msg::RotorSpeedArray> tar_speeds_pub_;
  std::optional<dparam::DynamicParamClient> dparam_cli_;
  std::optional<rqt::SyncServiceClientWrapper<tobas_dparam_msgs::srv::GetParams>> get_params_sc_;

  QMetaObject::Connection rotor_states_conn_;
  QTimer update_timer_;

  void updateActionAvailability();
  void publishTargetSppeds();
  bool loadCurrentGains();

private Q_SLOTS:
  void onStartButtonClicked();
  void onStopButtonClicked();
  void onSaveButtonClicked();

  void onTargetRPMChanged(int _rpm, size_t _ch);
  void onGainChanged(int _gain, size_t _ch);

  void onUpdateTimerTimeout();

  void rotorStatesCb(const tobas_msgs::msg::RotorStateArray::ConstSharedPtr& _cur_states);
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
};
}  // namespace tobas::gui::hws
