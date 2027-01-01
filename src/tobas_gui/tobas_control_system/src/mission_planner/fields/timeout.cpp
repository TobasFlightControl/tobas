// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_control_system/mission_planner/fields/timeout.hpp"

#include <algorithm>

#include <QHBoxLayout>

namespace tobas::gui::ctrl::field
{
TimeoutWidget::TimeoutWidget(double _default_seconds, const char* _description)
{
  setToolTip(_description);

  spin_box_ = new qt::SpinBox();
  spin_box_->setRange(0, 300);
  spin_box_->setSpecialValueText("No timeout");
  setValue(_default_seconds);
  spin_box_->setSuffix(" s");

  const auto cols = new QHBoxLayout(this);
  cols->addWidget(spin_box_);

  connect(spin_box_, qOverload<int>(&QSpinBox::valueChanged), this, &BaseFieldWidget::updated);
}

const char* TimeoutWidget::label() const
{
  return "Timeout";
}

double TimeoutWidget::getValue() const
{
  return spin_box_->value();
}

void TimeoutWidget::setValue(double _value)
{
  spin_box_->setValue(qRound(_value));
}
}  // namespace tobas::gui::ctrl::field
