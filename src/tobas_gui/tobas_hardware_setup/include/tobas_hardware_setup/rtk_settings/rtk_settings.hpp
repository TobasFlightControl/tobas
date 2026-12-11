// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>

#include <QLineEdit>
#include <QPushButton>

#include <tobas_qt_tools/widgets/password_edit.hpp>
#include <tobas_rqt_bridge/bridge.hpp>
#include <tobas_rqt_tools/sync_service_client.hpp>

#include <tobas_real_msgs/srv/get_ntrip_client_params.hpp>
#include <tobas_real_msgs/srv/set_ntrip_client_params.hpp>

#include "../base.hpp"

namespace tobas::gui::hws
{
class RtkSettingsWidget : public BaseWidget
{
  Q_OBJECT

  using self = RtkSettingsWidget;
  using super = BaseWidget;
  using GetParams = tobas_real_msgs::srv::GetNtripClientParams;
  using SetParams = tobas_real_msgs::srv::SetNtripClientParams;

public:
  explicit RtkSettingsWidget(const rqt::RosQtBridge& _bridge);

  const char* title() const override;
  void reset() override;
  void updateInternalDataStructures() override;
  void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation) override;
  void clearRosInterfaces() override;

private:
  std::optional<rqt::SyncServiceClientWrapper<GetParams>> get_params_sc_;
  std::optional<rqt::SyncServiceClientWrapper<SetParams>> set_params_sc_;
  bool settings_read_ = false;
  bool disarmed_ = false;

  QWidget* form_;
  QLineEdit* host_;
  QLineEdit* port_;
  QLineEdit* mount_point_;
  QLineEdit* user_name_;
  qt::PasswordEdit* password_;

  QPushButton* read_button_;
  QPushButton* save_button_;

  void updateControls();
  void clearForm();

private Q_SLOTS:
  void onReadButtonClicked();
  void onSaveButtonClicked();
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
};
}  // namespace tobas::gui::hws
