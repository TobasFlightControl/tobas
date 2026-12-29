// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_drone_core/propulsion_system/propulsion_system.hpp"

namespace tobas
{
void PropulsionSystemConfig::clear()
{
  rotors.clear();
}

double PropulsionSystemConfig::computeMinThrustSum()
{
  double sum = 0.0;
  for (const auto& [link_name, _] : rotors) {
    sum += minThrust(link_name);
  }
  return sum;
}
}  // namespace tobas
