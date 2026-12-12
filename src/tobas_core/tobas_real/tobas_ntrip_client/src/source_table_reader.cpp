// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ntrip_client/source_table_reader.hpp"

#include <algorithm>
#include <exception>
#include <iostream>
#include <sstream>
#include <utility>

#include <tobas_kdl/polar.hpp>
#include <tobas_std_tools/unit_conversions.hpp>

namespace tobas::ntrip
{
namespace
{
constexpr size_t kMountPointIndex = 1;
constexpr size_t kLatitudeIndex = 9;
constexpr size_t kLongitudeIndex = 10;
constexpr size_t kNmeaIndex = 11;

/** Convert latitude and longitude in degrees to Cartesian coordinates on the unit sphere. */
auto toUnitSphere(double _latitude_deg, double _longitude_deg)
{
  // `phi` is measured from the north pole, not the equator.
  return kdl::SphericalCoordinate(1.0, st::deg2rad(90.0 - _latitude_deg), st::deg2rad(_longitude_deg)).toCartesian();
}
}  // namespace

SourceTableReader::SourceTableReader(const std::string& _data)
{
  std::stringstream data_stream(_data);
  std::string record, column;

  while (std::getline(data_stream, record)) {
    // Skip lines that are not stream records, which start with STR.
    if (!record.starts_with("STR;")) {
      continue;
    }
    if (record.ends_with('\r')) {
      record.pop_back();
    }

    // Split the stream record into semicolon-separated columns.
    std::vector<std::string> columns;
    std::stringstream record_stream(record);
    while (std::getline(record_stream, column, ';')) {
      columns.push_back(column);
    }

    // Check that the columns reach at least the longitude.
    if (columns.size() <= kLongitudeIndex) {
      continue;
    }

    // Keep the stream record for distance-based sorting and NMEA lookup.
    mount_points_.push_back(columns);
  }

  std::cout << "Read " << mount_points_.size() << " mount points.\n";
}

std::vector<std::string> SourceTableReader::sortMountPoints(double _latitude_deg, double _longitude_deg) const
{
  const auto query_position = toUnitSphere(_latitude_deg, _longitude_deg);

  // Compare squared chord distances, which have the same ordering as great-circle distances.
  std::vector<std::pair<double, std::string>> mount_points;
  mount_points.reserve(mount_points_.size());
  for (const auto& columns : mount_points_) {
    assert(columns.size() > kLongitudeIndex);

    // Parse the mount point's latitude and longitude in degrees, skipping invalid values.
    double mp_lat_deg, mp_lon_deg;
    try {
      mp_lat_deg = std::stod(columns[kLatitudeIndex]);
    }
    catch (const std::exception& e) {
      std::cerr << "Failed to read the latitude of a mount point: " << e.what() << '\n';
      continue;
    }
    try {
      mp_lon_deg = std::stod(columns[kLongitudeIndex]);
    }
    catch (const std::exception& e) {
      std::cerr << "Failed to read the longitude of a mount point: " << e.what() << '\n';
      continue;
    }

    // Compute the squared chord distance from the query position on the unit sphere.
    const auto mp_position = toUnitSphere(mp_lat_deg, mp_lon_deg);
    const auto squared_distance = (mp_position - query_position).squaredNorm();
    mount_points.emplace_back(squared_distance, columns[kMountPointIndex]);
  }

  // Sort by ascending distance.
  std::sort(mount_points.begin(), mount_points.end());

  // Extract the mount point names in nearest-first order.
  std::vector<std::string> sorted_names;
  sorted_names.reserve(mount_points.size());
  for (const auto& mount_point : mount_points) {
    sorted_names.push_back(mount_point.second);
  }
  return sorted_names;
}

std::optional<bool> SourceTableReader::requiresGga(std::string_view _mount_point) const
{
  for (const auto& columns : mount_points_) {
    if (columns[kMountPointIndex] != _mount_point || columns.size() <= kNmeaIndex) {
      continue;
    }
    if (columns[kNmeaIndex] == "1") {
      return true;
    }
    if (columns[kNmeaIndex] == "0") {
      return false;
    }
  }
  return std::nullopt;
}
}  // namespace tobas::ntrip
