// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>

#include <QDir>
#include <QString>
#include <QTimer>
#include <QWidget>

#include <tobas_qt_tools/widgets/combo_box.hpp>

namespace tobas::gui::sim
{
class SbusWidget : public QWidget
{
  Q_OBJECT

  using self = SbusWidget;

public:
  explicit SbusWidget();

  std::optional<QString> devicePath() const;

private:
  const QDir dir_;

  qt::ComboBox* device_names_;

  QTimer scan_timer_;

private Q_SLOTS:
  void onScanTimerTimeout();
};
}  // namespace tobas::gui::sim
