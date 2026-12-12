// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>
#include <string>
#include <string_view>
#include <vector>

namespace tobas::ntrip
{
/** Ref: [Example source table](http://rtk2go.com:2101/) */
class SourceTableReader
{
public:
  /** Parse the source table given as a string. */
  explicit SourceTableReader(const std::string& _data);

  /** Sort the mount points by their distance from the given position in degrees, nearest first. */
  std::vector<std::string> sortMountPoints(double _latitude_deg, double _longitude_deg) const;

  /** Read the mount point's NMEA flag when the source table advertises it. */
  std::optional<bool> requiresGga(std::string_view _mount_point) const;

private:
  std::vector<std::vector<std::string>> mount_points_;  ///< Records read from the source table
};
}  // namespace tobas::ntrip
