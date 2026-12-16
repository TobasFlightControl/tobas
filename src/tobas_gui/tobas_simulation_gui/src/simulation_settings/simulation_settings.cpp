// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_simulation_gui/simulation_settings/simulation_settings.hpp"

#include <QVBoxLayout>

#include <tobas_gui_common/constants.hpp>
#include <tobas_qt_tools/util.hpp>
#include <tobas_qt_tools/widgets/label.hpp>

namespace fs = std::filesystem;

namespace tobas::gui::sim
{
SimulationSettingsWidget::SimulationSettingsWidget()
{
  const auto rows = new QVBoxLayout(this);
  rows->setContentsMargins(0, 0, 0, 0);

  const auto title = new qt::Label("Simulation Settings", cmn::kTitlePointSize, QFont::Bold);
  qt::addWidgetCenter(title, rows);

  const auto scroll_rows = qt::createScrollableQVBoxLayout(rows);

  world_ = new WorldWidget();
  scroll_rows->addWidget(world_);

  pose_ = new PoseWidget();
  scroll_rows->addWidget(pose_);

  sbus_ = new SbusWidget();
  scroll_rows->addWidget(sbus_);

  debug_ = new DebugWidget();
  scroll_rows->addWidget(debug_);

  model_error_ = new ModelErrorWidget();
  scroll_rows->addWidget(model_error_);

  scroll_rows->addStretch(1);
}

fs::path SimulationSettingsWidget::worldPath() const
{
  return world_->worldPath();
}

double SimulationSettingsWidget::x() const
{
  return pose_->x();
}

double SimulationSettingsWidget::y() const
{
  return pose_->y();
}

double SimulationSettingsWidget::z() const
{
  return pose_->z();
}

double SimulationSettingsWidget::roll() const
{
  return pose_->roll();
}

double SimulationSettingsWidget::pitch() const
{
  return pose_->pitch();
}

double SimulationSettingsWidget::yaw() const
{
  return pose_->yaw();
}

fs::path SimulationSettingsWidget::sbusDevicePath() const
{
  return sbus_->devicePath();
}

bool SimulationSettingsWidget::userDebug() const
{
  return debug_->userDebug();
}

double SimulationSettingsWidget::massScaleFactor() const
{
  return model_error_->massScaleFactor();
}

double SimulationSettingsWidget::thrustScaleFactor() const
{
  return model_error_->thrustScaleFactor();
}
}  // namespace tobas::gui::sim
