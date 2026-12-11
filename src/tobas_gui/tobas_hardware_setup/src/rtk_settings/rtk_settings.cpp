// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_setup/rtk_settings/rtk_settings.hpp"

#include <chrono>
#include <cstdint>
#include <exception>
#include <future>
#include <limits>

#include <QDebug>
#include <QFormLayout>
#include <QHBoxLayout>
#include <QIntValidator>
#include <QRegularExpression>
#include <QShowEvent>
#include <QVBoxLayout>

#include <tobas_constants/ros.hpp>
#include <tobas_path_tools/join.hpp>
#include <tobas_qt_tools/message.hpp>
#include <tobas_qt_tools/thread.hpp>
#include <tobas_qt_tools/widgets/wait_spinner.hpp>
#include <tobas_real_common/ros_interface.hpp>

using namespace std::chrono_literals;

namespace tobas::gui::hws
{
RtkSettingsWidget::RtkSettingsWidget(const rqt::RosQtBridge& _bridge)
{
  host_ = new QLineEdit();
  host_->setMinimumWidth(240);
  host_->setPlaceholderText("Hostname or IPv4 address");

  port_ = new QLineEdit();
  port_->setValidator(new QIntValidator(1, std::numeric_limits<uint16_t>::max(), port_));
  port_->setPlaceholderText("Typically 2101");

  mount_point_ = new QLineEdit();
  mount_point_->setPlaceholderText("e.g. MOUNT1");

  user_name_ = new QLineEdit();
  user_name_->setPlaceholderText("If required by the caster");

  password_ = new qt::PasswordEdit();
  password_->setPlaceholderText("Leave blank if not required");

  read_button_ = new QPushButton("Read Settings");
  save_button_ = new QPushButton("Save && Apply");

  form_ = new QWidget();
  const auto fields = new QFormLayout(form_);
  fields->setContentsMargins(0, 0, 0, 0);
  fields->addRow("Caster Host", host_);
  fields->addRow("Port", port_);
  fields->addRow("Mount Point", mount_point_);
  fields->addRow("User Name", user_name_);
  fields->addRow("Password", password_);

  const auto buttons = new QHBoxLayout();
  buttons->addWidget(read_button_);
  buttons->addWidget(save_button_);
  buttons->addStretch();

  const auto rows = new QVBoxLayout(this);
  rows->addWidget(form_, 0, Qt::AlignLeft);
  rows->addLayout(buttons);
  rows->addStretch();

  connect(read_button_, &QPushButton::clicked, this, &self::onReadButtonClicked);
  connect(save_button_, &QPushButton::clicked, this, &self::onSaveButtonClicked);
  connect(&_bridge, &rqt::RosQtBridge::armingReceived, this, &self::armingCb, Qt::QueuedConnection);

  clearForm();
  updateControls();
}

const char* RtkSettingsWidget::title() const
{
  return "RTK / NTRIP Settings";
}

void RtkSettingsWidget::reset()
{
  disarmed_ = false;
  updateControls();
}

void RtkSettingsWidget::updateInternalDataStructures()
{
}

void RtkSettingsWidget::initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation)
{
  if (_simulation) {
    return;
  }

  get_params_sc_.emplace(_node, path::join(_ns, kRemoteIfaceNS, real::service::kGetNtripParams));
  set_params_sc_.emplace(_node, path::join(_ns, kRemoteIfaceNS, real::service::kSetNtripParams));
}

void RtkSettingsWidget::clearRosInterfaces()
{
  get_params_sc_.reset();
  set_params_sc_.reset();

  settings_read_ = false;

  clearForm();
}

void RtkSettingsWidget::updateControls()
{
  const auto ros_initialized = get_params_sc_.has_value();
  const auto editable = ros_initialized && settings_read_;

  form_->setEnabled(editable);
  read_button_->setEnabled(ros_initialized);
  save_button_->setEnabled(editable && disarmed_);
  save_button_->setToolTip(disarmed_ ? "" : "Disarm the aircraft to save settings.");
}

void RtkSettingsWidget::clearForm()
{
  host_->clear();
  port_->clear();
  mount_point_->clear();
  user_name_->clear();
  password_->reset();
}

void RtkSettingsWidget::onReadButtonClicked()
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

  settings_read_ = true;
  clearForm();

  if (res->success) {
    host_->setText(QString::fromStdString(res->params.server_ip));
    port_->setText(QString::number(res->params.server_port));
    mount_point_->setText(QString::fromStdString(res->params.mount_point));
    user_name_->setText(QString::fromStdString(res->params.user_name));

    qt::qInfoBox(this, "NTRIP settings have been loaded successfully.");
  }
  else {
    qt::qInfoBox(this, "NTRIP is not configured on this aircraft.");
  }
}

void RtkSettingsWidget::onSaveButtonClicked()
{
  bool valid_port = false;
  const auto port = port_->text().toUShort(&valid_port);
  if (!valid_port || port == 0) {
    qt::qErrorBox(this, "Enter a port number between 1 and 65535.");
    return;
  }

  const auto req = std::make_shared<SetParams::Request>();
  req->params.server_ip = host_->text().toStdString();
  req->params.server_port = port;
  req->params.mount_point = mount_point_->text().toStdString();
  req->params.user_name = user_name_->text().toStdString();
  req->password = password_->text().toStdString();

  qt::WaitSpinnerWidget spinner(Qt::WindowModal, this);
  spinner.start();
  const auto res = set_params_sc_->sendRequestAndWait(req);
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

void RtkSettingsWidget::armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _arming)
{
  if (get_params_sc_) {
    disarmed_ = !_arming->data;
    updateControls();
  }
}
}  // namespace tobas::gui::hws
