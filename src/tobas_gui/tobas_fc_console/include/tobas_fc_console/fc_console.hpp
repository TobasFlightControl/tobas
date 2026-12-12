// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <memory>

#include <QComboBox>
#include <QPlainTextEdit>
#include <QProcess>
#include <QStringDecoder>
#include <QTimer>
#include <QWidget>

#include <tobas_qt_tools/widgets/animated_status_label.hpp>
#include <tobas_qt_tools/widgets/toggle_button.hpp>

namespace tobas::gui::console
{
class FcConsoleWidget : public QWidget
{
  Q_OBJECT

  using self = FcConsoleWidget;

Q_SIGNALS:
  void runningChanged(bool _running);

public:
  explicit FcConsoleWidget(QWidget* _parent = nullptr);
  ~FcConsoleWidget();

  void setEndpoint(const QString& _host, const QString& _user);
  bool isRunning() const;

  void start();
  void stop();
  void clear();

private:
  enum Status
  {
    kStopped,
    kWaiting,
    kReceiving,
    kStopping,
    kError,
  } status_ = kStopped;

  QString host_;
  QString user_;

  QString pending_output_;
  QProcess process_;
  QTimer flush_timer_;
  QStringDecoder stdout_decoder_{ QStringDecoder::Utf8 };
  QStringDecoder stderr_decoder_{ QStringDecoder::Utf8 };

  QComboBox* service_;
  qt::ToggleButton* start_stop_btn_;
  qt::AnimatedStatusLabel* status_label_;
  QPlainTextEdit* output_;

  void setStatus(Status _status);
  void updateActions();

  void queueOutput(const QString& _text);
  void readStandardOutput();
  void readStandardError();
  void readOutput();
  void flushOutput();
  void scrollToEnd();

  void onStartButtonClicked();
  void onStopButtonClicked();
  void onClearButtonClicked();
  void onSaveButtonClicked();

  void onWrapToggled(bool _checked);
  void onProcessFinished(int _code, QProcess::ExitStatus _status);
  void onProcessErrorOccurred(QProcess::ProcessError _error);

  friend QDebug operator<<(QDebug _debug, Status _status);
};
}  // namespace tobas::gui::console
