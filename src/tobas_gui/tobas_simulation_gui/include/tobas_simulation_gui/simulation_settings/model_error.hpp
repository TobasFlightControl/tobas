// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <QWidget>

#include <tobas_qt_tools/widgets/double_spin_box.hpp>

namespace tobas::gui::sim
{
class ModelErrorWidget : public QWidget
{
  Q_OBJECT

public:
  explicit ModelErrorWidget();

  double massScaleFactor() const;
  double thrustScaleFactor() const;

private:
  qt::DoubleSpinBox* mass_scale_factor_;
  qt::DoubleSpinBox* thrust_scale_factor_;
};
}  // namespace tobas::gui::sim
