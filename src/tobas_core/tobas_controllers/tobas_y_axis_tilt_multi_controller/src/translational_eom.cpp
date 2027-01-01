// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_y_axis_tilt_multi_controller/translational_eom.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>

#include <tobas_math/float.hpp>
#include <tobas_std_tools/universal_constants.hpp>

namespace tobas::y_axis_tilt_multicopter
{
TranslationalEoM::TranslationalEoM(const Drone& _drone, const kdl::Tree& _tree) : drone_(_drone), mass_holder_(_tree)
{
}

void TranslationalEoM::updateInternalDataStructures()
{
  mass_holder_.updateInternalDataStructures();
  min_thrust_sum_ = drone_.prop->computeMinThrustSum();
}

void TranslationalEoM::solve(
  const kdl::Vector& _tar_acc_w,
  double _tar_pitch,
  double _tar_yaw,
  const kdl::Vector& _ext_force_w,
  double& _ux_out,
  double& _uz_out,
  kdl::Rotation& _rot_out)
{
  // Compute the target force viewed from the world coordinate system.
  const auto& mass = mass_holder_.getMass();
  const auto grav_W = kdl::Vector::Z(-st::kGravity);
  auto f_W = mass * (_tar_acc_w - grav_W) - _ext_force_w;

  // Use the same vertical thrust floor as the landing detector to limit tilt changes at low thrust.
  f_W.z(std::max(f_W.z(), min_thrust_sum_));

  // Convert the target force to the local coordinate system before roll.
  const auto rot_WL = kdl::Rotation::RPY(0.0, _tar_pitch, _tar_yaw);
  const auto f_L = rot_WL.inverse(f_W);

  // Solve f_L.y() * cos(phi) + f_W.z() * sin(phi) = 0 even at low vertical thrust.
  // With no lateral or vertical force, keep the roll angle at zero.
  const auto phi = f_L.y() == 0.0 ? 0.0 : std::atan2(-f_L.y(), f_W.z());

  // Compute the third rotation matrix.
  const kdl::Vector n(std::cos(_tar_pitch), 0.0, std::sin(_tar_pitch));
  const auto rot_LB = kdl::Rotation::Rot(n, phi);

  // Compute the thrust sum viewed from the body coordinate system.
  const auto u = rot_LB.inverse(f_L);
  assert(math::isClose(u.y(), 0.0, 1e-3));
  _ux_out = u.x();
  _uz_out = u.z();

  // Compute the target attitude matrix after solving the nonlinear equation.
  _rot_out = rot_WL * rot_LB;
}
}  // namespace tobas::y_axis_tilt_multicopter
