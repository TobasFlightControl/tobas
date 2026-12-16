// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_simulation_gui/simulation_settings/propulsion.hpp"

#include <QFormLayout>
#include <QVBoxLayout>

#include <tobas_gui_common/constants.hpp>
#include <tobas_qt_tools/widgets/label.hpp>

namespace tobas::gui::sim
{
PropulsionWidget::PropulsionWidget()
{
  constexpr double kMinThrustScaleFactor = 0.01;
  constexpr double kMaxThrustScaleFactor = 1.0;
  thrust_scale_factor_ = new qt::DoubleSpinBox();
  thrust_scale_factor_->setToolTip(
    "Scale the applied thrust of all electric rotors "
    "without changing the estimated thrust or load torque at a given speed.");
  thrust_scale_factor_->setDecimals(2);
  thrust_scale_factor_->setRange(kMinThrustScaleFactor, kMaxThrustScaleFactor);
  thrust_scale_factor_->setSingleStep(0.01);
  thrust_scale_factor_->setValue(kMaxThrustScaleFactor);

  const auto form = new QFormLayout();
  form->addRow("Thrust Scale Factor", thrust_scale_factor_);
  form->labelForField(thrust_scale_factor_)->setToolTip(thrust_scale_factor_->toolTip());

  const auto rows = new QVBoxLayout(this);
  rows->addWidget(new qt::Label("Propulsion", cmn::kSubTitlePointSize, QFont::Bold));
  rows->addLayout(form);
}

double PropulsionWidget::thrustScaleFactor() const
{
  return thrust_scale_factor_->value();
}
}  // namespace tobas::gui::sim
