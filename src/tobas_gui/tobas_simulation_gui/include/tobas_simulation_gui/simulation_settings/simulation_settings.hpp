// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include "./debug.hpp"
#include "./pose.hpp"
#include "./propulsion.hpp"
#include "./sbus.hpp"
#include "./world/world.hpp"

namespace tobas::gui::sim
{
class SimulationSettingsWidget : public QWidget
{
  Q_OBJECT

public:
  explicit SimulationSettingsWidget();

  std::filesystem::path worldPath() const;

  double x() const;      // [m]
  double y() const;      // [m]
  double z() const;      // [m]
  double roll() const;   // [rad]
  double pitch() const;  // [rad]
  double yaw() const;    // [rad]

  double thrustScaleFactor() const;

  std::filesystem::path sbusDevicePath() const;

  bool userDebug() const;

private:
  WorldWidget* world_;
  PoseWidget* pose_;
  PropulsionWidget* propulsion_;
  SbusWidget* sbus_;
  DebugWidget* debug_;
};
}  // namespace tobas::gui::sim
