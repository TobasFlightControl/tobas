// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_flight_log_gui/recorder/recorder.hpp"

#include <filesystem>

#include <QDateTime>
#include <QFileInfo>
#include <QHBoxLayout>
#include <QLabel>
#include <QVBoxLayout>

#include <tobas_constants/path.hpp>
#include <tobas_qt_tools/layouts/form_layout.hpp>
#include <tobas_qt_tools/message.hpp>
#include <tobas_qt_tools/thread.hpp>
#include <tobas_qt_tools/widgets/wait_spinner.hpp>
#include <tobas_string_tools/core.hpp>

namespace fs = std::filesystem;

namespace tobas::gui::log
{
FlightLogRecorderWidget::FlightLogRecorderWidget(const rqt::RosQtBridge& _bridge)
{
  log_name_ = new qt::HistoryLineEdit();
  log_name_->setPlaceholderText("Automatic if left blank");
  log_name_->setEnabled(false);

  start_stop_button_ = new qt::ToggleButton("▶ Start Recording", "■ Stop Recording");

  duration_ = new QLCDNumber(8);
  duration_->setSegmentStyle(QLCDNumber::Flat);

  file_size_ = new qt::HPositionBarWidget();
  file_size_->setLower(0);
  file_size_->setMinimum(0);

  message_count_ = new qt::FramedLabel();

  reset();

  // Layout
  const auto name_cols = new QHBoxLayout();
  name_cols->addWidget(new QLabel("Log Name"));
  name_cols->addWidget(log_name_);

  const auto ctrl_cols = new QHBoxLayout();
  ctrl_cols->addWidget(start_stop_button_);
  ctrl_cols->addStretch(1);
  ctrl_cols->addWidget(duration_);

  const auto state_form = new qt::FormLayout();
  state_form->addVAlignedRow("File Size", file_size_);
  state_form->addVAlignedRow("Message Count", message_count_);

  const auto root_rows = new QVBoxLayout(this);
  root_rows->setContentsMargins(0, 0, 0, 0);
  root_rows->addLayout(name_cols);
  root_rows->addLayout(ctrl_cols);
  root_rows->addLayout(state_form);

  // Connection
  connect(log_name_, &QLineEdit::textChanged, this, &self::onLogNameChanged);
  connect(start_stop_button_, &qt::ToggleButton::checked, this, &self::onStartRequested);
  connect(start_stop_button_, &qt::ToggleButton::unchecked, this, &self::onStopRequested);
  connect(&_bridge, &rqt::RosQtBridge::rosbagStateReceived, this, &self::rosbagStateCb, Qt::QueuedConnection);
}

void FlightLogRecorderWidget::reset()
{
  start_stop_button_->setChecked(false);
  start_stop_button_->setEnabled(false);
  log_name_->setEnabled(false);

  clearRosbagStateViewerWidgets();

  rosbag_state_received_ = false;
}

void FlightLogRecorderWidget::initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns)
{
  // The vehicle namespace is /<drone>/<id>.
  drone_name_ = QString::fromStdString(_ns).section('/', 0, 0, QString::SectionSkipEmpty);

  start_thread_.initializeRosInterfaces(_node, _ns);
  stop_thread_.initializeRosInterfaces(_node, _ns);
}

void FlightLogRecorderWidget::clearRosInterfaces()
{
  drone_name_.clear();

  start_thread_.clearRosInterfaces();
  stop_thread_.clearRosInterfaces();
}

void FlightLogRecorderWidget::updateStartStopButtonAvailability()
{
  const auto log_name = log_name_->text();
  const auto log_name_valid = log_name.isEmpty() || str::isValidFileName(log_name.toStdString());
  start_stop_button_->setEnabled(log_name_valid && rosbag_state_received_);
}

void FlightLogRecorderWidget::clearRosbagStateViewerWidgets()
{
  duration_->display("00:00:00");

  file_size_->setUpper(0);
  file_size_->setCenterText("0 MB");

  message_count_->setText("0");
}

void FlightLogRecorderWidget::onLogNameChanged()
{
  updateStartStopButtonAvailability();
}

void FlightLogRecorderWidget::onStartRequested()
{
  auto log_name = log_name_->text();
  if (log_name.isEmpty()) {
    log_name = QDateTime::currentDateTime().toString("yyyy-MM-dd_HH-mm-ss") + '_' + drone_name_;
  }
  start_thread_.setLogName(log_name);

  qt::WaitSpinnerWidget spinner(Qt::WindowModal, this);
  spinner.start();
  const auto [success, message] = qt::startThreadAndWait(start_thread_, &RecordStartThread::finished);
  spinner.stop();

  if (!success) {
    qt::qErrorBox(this, message);
    start_stop_button_->setChecked(false);
    return;
  }

  log_name_->setEnabled(false);
  clearRosbagStateViewerWidgets();

  qt::qInfoBox(this, "Flight log recording has started.");
}

void FlightLogRecorderWidget::onStopRequested()
{
  qt::WaitSpinnerWidget spinner(Qt::WindowModal, this);
  spinner.start();
  const auto [success, message, log_path] = qt::startThreadAndWait(stop_thread_, &RecordStopThread::finished);
  spinner.stop();

  if (!success) {
    qt::qErrorBox(this, message);
    start_stop_button_->setChecked(true);
    return;
  }

  const auto log_name = QFileInfo(log_path).fileName();
  const auto is_real = log_path.startsWith(kRosbagDirRoot);
  Q_EMIT recordFinished(log_name, is_real);

  // Add the log name to the history and clear it.
  log_name_->addHistory(log_name);
  log_name_->clear();

  clearRosbagStateViewerWidgets();

  qt::qInfoBox(this, "Flight log recording has stopped.");
}

void FlightLogRecorderWidget::rosbagStateCb(const tobas_msgs::msg::RosbagState::ConstSharedPtr& _msg)
{
  rosbag_state_received_ = true;

  // Switch and enable the widget state according to the current recorder state.
  updateStartStopButtonAvailability();
  start_stop_button_->setChecked(_msg->recording);

  if (_msg->recording) {
    log_name_->setText(fs::path(_msg->file_path).lexically_normal().filename().c_str());
    log_name_->setEnabled(false);

    const auto& total_secs = _msg->duration.sec;
    const auto hours = total_secs / 3600;
    const auto minutes = (total_secs % 3600) / 60;
    const auto seconds = total_secs % 60;
    const auto hhmmss = QString("%1:%2:%3")
                          .arg(hours, 2, 10, QLatin1Char('0'))
                          .arg(minutes, 2, 10, QLatin1Char('0'))
                          .arg(seconds, 2, 10, QLatin1Char('0'));
    duration_->display(hhmmss);

    file_size_->setUpper(_msg->file_size);
    file_size_->setMaximum(_msg->file_size + _msg->available_size);
    file_size_->setCenterText(QString::number(_msg->file_size / 1'000'000) + " MB");

    message_count_->setText(QString::number(_msg->message_count));
  }
  else {
    log_name_->setEnabled(true);
    clearRosbagStateViewerWidgets();
  }
}
}  // namespace tobas::gui::log
