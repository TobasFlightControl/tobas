// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_algorithm/core.hpp"

#include <cassert>
#include <cmath>
#include <numbers>

#include <tobas_math/core.hpp>

namespace tobas::algo
{
double wrapPi(double _angle)
{
  return math::wrap(_angle, std::numbers::pi);
}

void clamp2d(double& _x, double& _y, double _max_length)
{
  assert(_max_length >= 0.0);

  const auto length = std::hypot(_x, _y);
  if (length > _max_length) {
    const auto scale = _max_length / length;
    _x *= scale;
    _y *= scale;
  }
}
}  // namespace tobas::algo
