// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>

#include <QString>

#include "./debug.hpp"
#include "./model_error.hpp"
#include "./pose.hpp"
#include "./sbus.hpp"
#include "./world/world.hpp"

namespace tobas::gui::sim
{
class SimulationSettingsWidget : public QWidget
{
  Q_OBJECT

public:
  explicit SimulationSettingsWidget();

  std::optional<QString> worldPath() const;

  double x() const;      // [m]
  double y() const;      // [m]
  double z() const;      // [m]
  double roll() const;   // [rad]
  double pitch() const;  // [rad]
  double yaw() const;    // [rad]

  std::optional<QString> sbusDevicePath() const;

  bool userDebug() const;

  double massScaleFactor() const;
  double thrustScaleFactor() const;

private:
  WorldWidget* world_;
  PoseWidget* pose_;
  SbusWidget* sbus_;
  DebugWidget* debug_;
  ModelErrorWidget* model_error_;
};
}  // namespace tobas::gui::sim
