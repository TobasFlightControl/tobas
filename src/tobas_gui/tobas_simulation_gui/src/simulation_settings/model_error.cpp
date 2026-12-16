// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_simulation_gui/simulation_settings/model_error.hpp"

#include <QFormLayout>
#include <QVBoxLayout>

#include <tobas_gui_common/constants.hpp>
#include <tobas_qt_tools/widgets/label.hpp>

namespace tobas::gui::sim
{
ModelErrorWidget::ModelErrorWidget()
{
  mass_scale_factor_ = new qt::DoubleSpinBox();
  mass_scale_factor_->setToolTip(
    "Scale the mass and inertia tensor of every link in Gazebo without changing the controller's model.");
  mass_scale_factor_->setDecimals(2);
  mass_scale_factor_->setRange(0.1, 10.0);
  mass_scale_factor_->setSingleStep(0.1);
  mass_scale_factor_->setValue(1.0);

  thrust_scale_factor_ = new qt::DoubleSpinBox();
  thrust_scale_factor_->setToolTip(
    "Scale the applied thrust of all electric rotors "
    "without changing the estimated thrust or load torque at a given speed.");
  thrust_scale_factor_->setDecimals(2);
  thrust_scale_factor_->setRange(0.01, 1.0);
  thrust_scale_factor_->setSingleStep(0.01);
  thrust_scale_factor_->setValue(1.0);

  const auto form = new QFormLayout();
  form->addRow("Mass Scale Factor", mass_scale_factor_);
  form->labelForField(mass_scale_factor_)->setToolTip(mass_scale_factor_->toolTip());
  form->addRow("Thrust Scale Factor", thrust_scale_factor_);
  form->labelForField(thrust_scale_factor_)->setToolTip(thrust_scale_factor_->toolTip());

  const auto rows = new QVBoxLayout(this);
  rows->addWidget(new qt::Label("Model Error", cmn::kSubTitlePointSize, QFont::Bold));
  rows->addLayout(form);
}

double ModelErrorWidget::massScaleFactor() const
{
  return mass_scale_factor_->value();
}

double ModelErrorWidget::thrustScaleFactor() const
{
  return thrust_scale_factor_->value();
}
}  // namespace tobas::gui::sim
