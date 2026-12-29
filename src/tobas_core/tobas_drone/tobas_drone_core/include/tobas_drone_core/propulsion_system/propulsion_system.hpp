// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <expected>
#include <string>

#include <yaml-cpp/yaml.h>

#include "./rotor.hpp"
#include "./type.hpp"

namespace tobas
{
class PropulsionSystemConfig
{
public:
  using SharedPtr = std::shared_ptr<PropulsionSystemConfig>;
  using ConstSharedPtr = std::shared_ptr<const PropulsionSystemConfig>;

  RotorConfigMap rotors;

  virtual void clear();

  virtual std::expected<void, std::string> validate() const = 0;

  virtual std::expected<void, std::string> load(const YAML::Node& _node) = 0;
  virtual YAML::Node dump() const = 0;

  virtual PropulsionSystem type() const = 0;

  virtual double minSpeed(const std::string& _link_name) = 0;
  virtual double maxSpeed(const std::string& _link_name) = 0;

  virtual double minThrust(const std::string& _link_name) = 0;
  virtual double maxThrust(const std::string& _link_name) = 0;

  virtual double thrustFromThrottle(const std::string& _link_name, double _throttle) = 0;

  /** Compute the sum of the minimum thrusts of all configured rotors [N]. */
  double computeMinThrustSum();

  inline size_t numRotors() const;
};

inline size_t PropulsionSystemConfig::numRotors() const
{
  return rotors.size();
}
}  // namespace tobas
