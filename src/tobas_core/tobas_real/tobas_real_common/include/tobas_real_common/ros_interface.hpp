// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

namespace tobas::real
{
namespace topic
{
static constexpr char kImuRaw[] = "real/imu_raw";
static constexpr char kImuFilt[] = "real/imu_filtered";
static constexpr char kMagneticField[] = "real/magnetic_field";
static constexpr char kRtcmCorrection[] = "rtcm_correction";
static constexpr char kRtcmStatus[] = "rtcm_status";
}  // namespace topic

namespace service
{
static constexpr char kGetNtripParams[] = "get_ntrip_parameters";
static constexpr char kSetNtripParams[] = "set_ntrip_parameters";
static constexpr char kClearNtripParams[] = "clear_ntrip_parameters";
}  // namespace service
}  // namespace tobas::real
