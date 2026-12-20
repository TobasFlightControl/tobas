// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_setup_assistant/setting_tabs/hardware/fc3xx.hpp"

namespace tobas::gui::sa::hw
{
const char* FC3xxWidget::name() const
{
  return "Tobas FC3xx";
}

const char* FC3xxWidget::hardwarePackage() const
{
  return "tobas_fc3xx_ros";
}

int FC3xxWidget::magUpdateRate() const
{
  return 100;  // IIS2MDCDriverNode samples every 10 ms.
}
}  // namespace tobas::gui::sa::hw
