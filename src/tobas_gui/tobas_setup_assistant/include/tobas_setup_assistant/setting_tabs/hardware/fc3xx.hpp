// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include "./fc2xx.hpp"

namespace tobas::gui::sa::hw
{
// FC3xx shares the FC2xx sensor models and actuator capabilities.
class FC3xxWidget : public FC2xxWidget
{
  Q_OBJECT

public:
  const char* name() const override;
  const char* hardwarePackage() const override;
  int magUpdateRate() const override;
};
}  // namespace tobas::gui::sa::hw
