// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include "./base.hpp"

namespace tobas::traj
{
/**
 * Minimum-time transition to a target velocity and acceleration with free final position.
 * An initial acceleration outside the limit returns to the allowed range at maximum jerk.
 * The target acceleration must be within the limit and is held after duration().
 */
class JerkLimitedVelocityTrajectory : public TrajectoryGenerator
{
public:
  explicit JerkLimitedVelocityTrajectory(
    double _p0,
    double _v0,
    double _a0,
    double _vf,
    double _af,
    double _max_jerk,
    double _max_acc);

  TrajectoryPoint get(double _t) const noexcept override;
  double duration() const noexcept override;

private:
  TrajectoryPoint start_, plateau_, ramp_down_, end_;
  double j1_, j3_;       ///< Signed jerk of the first and last ramps.
  double t1_, t2_, t3_;  ///< End time of each segment.
};
}  // namespace tobas::traj
