// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>
#include <vector>

#include "./network_interface.hpp"

namespace tobas::cyclonedds
{
struct Data
{
  std::vector<NetworkInterface> interfaces;
  bool redundant_networking = false;
  std::optional<int> domain_id;
};
}  // namespace tobas::cyclonedds
