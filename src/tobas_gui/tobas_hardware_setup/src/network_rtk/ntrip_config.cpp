// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_setup/network_rtk/ntrip_config.hpp"

#include <algorithm>
#include <cstdint>
#include <limits>
#include <memory>

#include <QFormLayout>
#include <QHBoxLayout>
#include <QIntValidator>
#include <QLabel>
#include <QVBoxLayout>

#include <tobas_constants/ros.hpp>
#include <tobas_gui_common/constants.hpp>
#include <tobas_path_tools/join.hpp>
#include <tobas_qt_tools/font.hpp>
#include <tobas_qt_tools/message.hpp>
#include <tobas_qt_tools/widgets/wait_spinner.hpp>
#include <tobas_real_common/ros_interface.hpp>

namespace tobas::gui::hws
{
NtripConfigWidget::NtripConfigWidget(const rqt::RosQtBridge& _bridge)
{
  host_ = new QLineEdit();
  host_->setPlaceholderText("Hostname or IPv4 address");

  port_ = new QLineEdit();
  port_->setValidator(new QIntValidator(1, std::numeric_limits<uint16_t>::max(), port_));
  port_->setPlaceholderText("Typically 2101");

  mount_point_ = new QLineEdit();
  mount_point_->setPlaceholderText("e.g. MOUNT1");

  user_name_ = new qt::PasswordEdit("user name");
  user_name_->setPlaceholderText("If required by the caster");

  password_ = new qt::PasswordEdit();
  password_->setPlaceholderText("Leave blank if not required");

  read_button_ = new QPushButton("Read Settings");
  save_button_ = new QPushButton("Save && Apply");
  clear_button_ = new QPushButton("Clear Settings");

  const auto form = new QFormLayout();
  form->setContentsMargins(0, 0, 0, 0);
  form->addRow("Caster Host", host_);
  form->addRow("Port", port_);
  form->addRow("Mount Point", mount_point_);
  form->addRow("User Name", user_name_);
  form->addRow("Password", password_);

  const auto button_cols = new QHBoxLayout();
  for (auto* button : { read_button_, clear_button_, save_button_ }) {
    button->setFixedWidth(120);
    button_cols->addWidget(button, 1);
  }

  const auto title = new QLabel("NTRIP Settings");
  title->setFont(qt::makeFont(cmn::kSubTitlePointSize, QFont::Bold));

  const auto root_rows = new QVBoxLayout(this);
  root_rows->setContentsMargins(0, 0, 0, 0);
  root_rows->addWidget(title);
  root_rows->addLayout(form);
  root_rows->addLayout(button_cols);
  root_rows->addStretch();

  connect(read_button_, &QPushButton::clicked, this, &self::onReadButtonClicked);
  connect(save_button_, &QPushButton::clicked, this, &self::onSaveButtonClicked);
  connect(clear_button_, &QPushButton::clicked, this, &self::onClearButtonClicked);
  connect(&_bridge, &rqt::RosQtBridge::armingReceived, this, &self::armingCb, Qt::QueuedConnection);

  clearForm();
  updateControls();
}

void NtripConfigWidget::reset()
{
  disarmed_ = false;
  updateControls();
}

void NtripConfigWidget::initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation)
{
  if (_simulation) {
    return;
  }

  get_params_sc_.emplace(_node, path::join(_ns, kRemoteIfaceNS, real::service::kGetNtripParams));
  set_params_sc_.emplace(_node, path::join(_ns, kRemoteIfaceNS, real::service::kSetNtripParams));
  clear_params_sc_.emplace(_node, path::join(_ns, kRemoteIfaceNS, real::service::kClearNtripParams));
}

void NtripConfigWidget::clearRosInterfaces()
{
  get_params_sc_.reset();
  set_params_sc_.reset();
  clear_params_sc_.reset();

  clearForm();
}

void NtripConfigWidget::updateControls()
{
  const auto ros_initialized = get_params_sc_.has_value();

  read_button_->setEnabled(ros_initialized);

  save_button_->setEnabled(ros_initialized && disarmed_);
  save_button_->setToolTip(
    disarmed_ ? "Save and apply the entered NTRIP settings on the aircraft." : "Disarm the aircraft to save settings.");

  clear_button_->setEnabled(ros_initialized && disarmed_);
  clear_button_->setToolTip(
    disarmed_ ? "Clear the NTRIP settings stored on the aircraft." : "Disarm the aircraft to clear settings.");
}

void NtripConfigWidget::clearForm()
{
  host_->clear();
  port_->clear();
  mount_point_->clear();
  user_name_->reset();
  password_->reset();
}

void NtripConfigWidget::onReadButtonClicked()
{
  const auto req = std::make_shared<GetParams::Request>();

  qt::WaitSpinnerWidget spinner(Qt::WindowModal, this);
  spinner.start();
  const auto res = get_params_sc_->sendRequestAndWait(req);
  spinner.stop();

  if (!res) {
    qt::qErrorBox(this, "No response from the NTRIP settings service.");
    return;
  }

  clearForm();

  if (res->success) {
    host_->setText(QString::fromStdString(res->params.server_host));
    port_->setText(QString::number(res->params.server_port));
    mount_point_->setText(QString::fromStdString(res->params.mount_point));
    user_name_->setText(QString::fromStdString(res->params.user_name));

    qt::qInfoBox(this, "NTRIP settings have been loaded successfully.");
  }
  else {
    qt::qInfoBox(this, "NTRIP is not configured on this aircraft.");
  }
}

void NtripConfigWidget::onSaveButtonClicked()
{
  if (!qt::yesOrNo(this, "Do you want to save and apply these NTRIP settings to the aircraft?", qt::WARN)) {
    return;
  }

  bool valid_port = false;
  const auto port = port_->text().toUShort(&valid_port);
  if (!valid_port || port == 0) {
    qt::qErrorBox(this, "Enter a port number between 1 and 65535.");
    return;
  }

  // Keep the client alive if Qt processes a disconnect while waiting for the service response.
  auto client = set_params_sc_;
  if (!client || !disarmed_) {
    return;
  }

  const auto req = std::make_shared<SetParams::Request>();
  req->params.server_host = host_->text().toStdString();
  req->params.server_port = port;
  req->params.mount_point = mount_point_->text().toStdString();
  req->params.user_name = user_name_->text().toStdString();
  req->password = password_->text().toStdString();

  qt::WaitSpinnerWidget spinner(Qt::WindowModal, this);
  spinner.start();
  const auto res = client->sendRequestAndWait(req);
  spinner.stop();

  if (!res) {
    qt::qErrorBox(this, "No response from the NTRIP settings service.");
    return;
  }

  if (!res->success) {
    qt::qErrorBox(this, QString::fromStdString(res->message));
    return;
  }

  password_->reset();
  qt::qInfoBox(
    this, "Settings have been saved successfully. The aircraft will connect to the caster when it has a GNSS fix.");
}

void NtripConfigWidget::onClearButtonClicked()
{
  if (!qt::yesOrNo(
        this,
        "Do you want to clear the NTRIP settings on the aircraft and stop receiving corrections from the caster?",
        qt::WARN)) {
    return;
  }

  // Keep the client alive if Qt processes a disconnect while waiting for the service response.
  auto client = clear_params_sc_;
  if (!client || !disarmed_) {
    return;
  }

  const auto req = std::make_shared<ClearParams::Request>();

  qt::WaitSpinnerWidget spinner(Qt::WindowModal, this);
  spinner.start();
  const auto res = client->sendRequestAndWait(req);
  spinner.stop();

  if (!res) {
    qt::qErrorBox(this, "No response from the NTRIP settings service.");
    return;
  }

  if (!res->success) {
    qt::qErrorBox(this, QString::fromStdString(res->message));
    return;
  }

  clearForm();
  qt::qInfoBox(this, "NTRIP settings have been cleared on the aircraft.");
}

void NtripConfigWidget::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  if (get_params_sc_) {
    disarmed_ = !_arming->data;
    updateControls();
  }
}
}  // namespace tobas::gui::hws
