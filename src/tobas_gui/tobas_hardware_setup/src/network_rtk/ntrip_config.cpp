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
#include <QUrl>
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
namespace
{
bool isValidCasterHost(const QString& _host)
{
  // Require four decimal octets when the input contains only digits and dots.
  if (std::ranges::all_of(_host, [](QChar _ch) { return _ch.isDigit() || _ch == '.'; })) {
    const auto octets = _host.split('.');
    const auto is_valid_octet = [](const QString& _octet)
    {
      bool ok = false;
      const auto value = _octet.toUInt(&ok);
      return ok && value <= 255 && QString::number(value) == _octet;
    };
    return octets.size() == 4 && std::ranges::all_of(octets, is_valid_octet);
  }

  // Check hostname syntax and reject IPv6 literals because the client uses IPv4.
  QUrl url;
  url.setHost(_host, QUrl::DecodedMode);
  return url.isValid() && !url.host().isEmpty() && !url.host().contains(':');
}
}  // namespace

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

  validation_error_ = new qt::Label();
  validation_error_->setTextColor(Qt::red);
  validation_error_->setWordWrap(true);

  const auto form = new QFormLayout();
  form->setContentsMargins(0, 0, 0, 0);
  form->addRow("Caster Host", host_);
  form->addRow("Port", port_);
  form->addRow("Mount Point", mount_point_);
  form->addRow("User Name", user_name_);
  form->addRow("Password", password_);

  const auto button_cols = new QHBoxLayout();
  for (auto* button : { read_button_, save_button_, clear_button_ }) {
    button->setFixedWidth(120);
    button_cols->addWidget(button);
  }
  button_cols->addStretch(1);

  const auto title = new QLabel("NTRIP Settings");
  title->setFont(qt::makeFont(cmn::kSubTitlePointSize, QFont::Bold));

  const auto root_rows = new QVBoxLayout(this);
  root_rows->setContentsMargins(0, 0, 0, 0);
  root_rows->addWidget(title);
  root_rows->addLayout(form);
  root_rows->addWidget(validation_error_);
  root_rows->addLayout(button_cols);
  root_rows->addStretch(1);

  connect(host_, &QLineEdit::textChanged, this, &self::onFieldChanged);
  connect(port_, &QLineEdit::textChanged, this, &self::onFieldChanged);
  connect(mount_point_, &QLineEdit::textChanged, this, &self::onFieldChanged);
  connect(read_button_, &QPushButton::clicked, this, &self::onReadButtonClicked);
  connect(save_button_, &QPushButton::clicked, this, &self::onSaveButtonClicked);
  connect(clear_button_, &QPushButton::clicked, this, &self::onClearButtonClicked);
  connect(&_bridge, &rqt::RosQtBridge::armingReceived, this, &self::armingCb, Qt::QueuedConnection);

  reset();
}

void NtripConfigWidget::reset()
{
  disarmed_ = false;
  show_validation_errors_ = false;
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
  const auto error = validationError();

  validation_error_->setText(error.value_or(""));
  validation_error_->setVisible(show_validation_errors_ && error.has_value());

  read_button_->setEnabled(ros_initialized);

  save_button_->setEnabled(ros_initialized && disarmed_ && !error);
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

  show_validation_errors_ = false;
  updateControls();
}

std::optional<QString> NtripConfigWidget::validationError() const
{
  const auto host = host_->text().trimmed();
  if (host.isEmpty()) {
    return "Enter a caster host.";
  }
  if (!isValidCasterHost(host)) {
    return "Enter a valid hostname or IPv4 address.";
  }

  if (port_->text().isEmpty()) {
    return "Enter a port number.";
  }
  if (!port_->hasAcceptableInput()) {
    return "Enter a port number between 1 and 65535.";
  }

  const auto mount_point = mount_point_->text().trimmed();
  if (mount_point.isEmpty()) {
    return "Enter a mount point.";
  }
  if (std::ranges::any_of(
        mount_point, [](QChar _ch) { return _ch.isSpace() || _ch.category() == QChar::Other_Control; })) {
    return "Enter a mount point without spaces or control characters.";
  }

  return std::nullopt;
}

void NtripConfigWidget::onFieldChanged()
{
  show_validation_errors_ = true;
  updateControls();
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

  // Keep the client alive if Qt processes a disconnect while waiting for the service response.
  auto client = set_params_sc_;
  if (!client || !disarmed_) {
    return;
  }

  const auto req = std::make_shared<SetParams::Request>();
  req->params.server_host = host_->text().trimmed().toStdString();
  req->params.server_port = port_->validator()->locale().toUShort(port_->text());
  req->params.mount_point = mount_point_->text().trimmed().toStdString();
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
  qt::qInfoBox(this, "The aircraft successfully connected to the NTRIP caster and saved the settings.");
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
