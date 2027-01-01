// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_trajectory_generation/offline/jerk_limited_velocity.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tobas::traj
{
namespace
{
/** Integrate one constant-jerk segment. */
TrajectoryPoint advance(const TrajectoryPoint& _start, double _jerk, double _dt) noexcept
{
  return {
    _start.p + _dt * (_start.v + _dt * (_start.a / 2 + _jerk * _dt / 6)),
    _start.v + _dt * (_start.a + _jerk * _dt / 2),
    _start.a + _jerk * _dt,
  };
}
}  // namespace

JerkLimitedVelocityTrajectory::JerkLimitedVelocityTrajectory(
  double _p0,
  double _v0,
  double _a0,
  double _vf,
  double _af,
  double _max_jerk,
  double _max_acc)
  : start_{ _p0, _v0, _a0 }
{
  if (!std::isfinite(_max_jerk) || _max_jerk <= 0.0 || !std::isfinite(_max_acc) || _max_acc <= 0.0) {
    throw std::invalid_argument("Jerk and acceleration limits must be finite and positive.");
  }
  if (!std::isfinite(_af) || std::abs(_af) > _max_acc) {
    throw std::invalid_argument("Target acceleration must be within the acceleration limit.");
  }

  // Subtract the velocity change of a direct ramp from a0 to af. The sign of the
  // remaining change selects a positive or negative peak. Zero needs only one ramp.
  const auto dv = _vf - _v0;
  const auto remaining = dv - (_a0 + _af) * std::abs(_af - _a0) / (2 * _max_jerk);
  auto peak = _af;
  double hold = 0.0;
  if (remaining != 0.0) {
    // Extending the direct ramp past the endpoint on this side adds two triangular
    // areas whose combined signed velocity change is (peak^2 - edge^2) / jerk.
    const auto edge = remaining > 0.0 ? std::max(_a0, _af) : std::min(_a0, _af);
    const auto magnitude = std::sqrt(edge * edge + _max_jerk * std::abs(remaining));
    peak = std::copysign(std::min(magnitude, _max_acc), remaining);
    if (magnitude > _max_acc) {
      // Hold the limit for the velocity change the two ramps cannot supply.
      const auto ramp_dv =
        ((_a0 + peak) * std::abs(peak - _a0) + (peak + _af) * std::abs(_af - peak)) / (2 * _max_jerk);
      hold = std::max(0.0, (dv - ramp_dv) / peak);
    }
  }

  j1_ = std::copysign(_max_jerk, peak - _a0);
  j3_ = std::copysign(_max_jerk, _af - peak);
  const auto last_ramp_duration = std::abs(_af - peak) / _max_jerk;
  t1_ = std::abs(peak - _a0) / _max_jerk;
  t2_ = t1_ + hold;
  t3_ = t2_ + last_ramp_duration;

  plateau_ = advance(start_, j1_, t1_);
  plateau_.a = peak;
  ramp_down_ = advance(plateau_, 0.0, hold);
  end_ = { advance(ramp_down_, j3_, last_ramp_duration).p, _vf, _af };
}

TrajectoryPoint JerkLimitedVelocityTrajectory::get(double _t) const noexcept
{
  if (_t <= 0.0) {
    return start_;
  }
  if (_t < t1_) {
    return advance(start_, j1_, _t);
  }
  if (_t < t2_) {
    return advance(plateau_, 0.0, _t - t1_);
  }
  if (_t < t3_) {
    return advance(ramp_down_, j3_, _t - t2_);
  }
  return advance(end_, 0.0, _t - t3_);
}

double JerkLimitedVelocityTrajectory::duration() const noexcept
{
  return t3_;
}
}  // namespace tobas::traj
