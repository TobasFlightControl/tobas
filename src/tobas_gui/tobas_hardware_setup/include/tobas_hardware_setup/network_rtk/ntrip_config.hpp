// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>
#include <string>

#include <QLineEdit>
#include <QPushButton>

#include <tobas_qt_tools/widgets/label.hpp>
#include <tobas_qt_tools/widgets/password_edit.hpp>
#include <tobas_qt_tools/widgets/widget.hpp>
#include <tobas_rqt_bridge/bridge.hpp>
#include <tobas_rqt_tools/sync_service_client.hpp>

#include <std_srvs/srv/trigger.hpp>

#include <tobas_real_msgs/srv/get_ntrip_client_params.hpp>
#include <tobas_real_msgs/srv/set_ntrip_client_params.hpp>

namespace tobas::gui::hws
{
class NtripConfigWidget : public qt::Widget
{
  Q_OBJECT

  using self = NtripConfigWidget;
  using GetParams = tobas_real_msgs::srv::GetNtripClientParams;
  using SetParams = tobas_real_msgs::srv::SetNtripClientParams;
  using ClearParams = std_srvs::srv::Trigger;

public:
  explicit NtripConfigWidget(const rqt::RosQtBridge& _bridge);

  void reset();
  void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation);
  void clearRosInterfaces();

private:
  std::optional<rqt::SyncServiceClientWrapper<GetParams>> get_params_sc_;
  std::optional<rqt::SyncServiceClientWrapper<SetParams>> set_params_sc_;
  std::optional<rqt::SyncServiceClientWrapper<ClearParams>> clear_params_sc_;
  bool disarmed_ = false;
  bool show_validation_errors_ = false;

  QLineEdit* host_;
  QLineEdit* port_;
  QLineEdit* mount_point_;
  qt::PasswordEdit* user_name_;
  qt::PasswordEdit* password_;

  QPushButton* read_button_;
  QPushButton* save_button_;
  QPushButton* clear_button_;
  qt::Label* validation_error_;

  void updateControls();
  void clearForm();
  std::optional<QString> validationError() const;

private Q_SLOTS:
  void onFieldChanged();
  void onReadButtonClicked();
  void onSaveButtonClicked();
  void onClearButtonClicked();
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming);
};
}  // namespace tobas::gui::hws
