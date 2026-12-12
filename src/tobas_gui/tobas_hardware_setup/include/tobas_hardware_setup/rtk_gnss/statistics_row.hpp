// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <cstddef>

#include <QElapsedTimer>
#include <QTreeWidgetItem>

#include <tobas_real_msgs/msg/rtcm_status.hpp>

namespace tobas::gui::hws
{
struct StatisticsRow
{
  enum Column : size_t
  {
    kName,
    kStation,
    kReceived,
    kUsed,
    kNotUsed,
    kUnknownUsage,
    kErrors,
    kLastReceived,
  };

  QTreeWidgetItem* item = nullptr;
  QElapsedTimer last_received;

  quint64 received = 0;
  quint64 used = 0;
  quint64 not_used = 0;
  quint64 errors = 0;

  /** Record an RTCM report and update the displayed counts, station ID, and reception age. */
  void record(const tobas_real_msgs::msg::RtcmStatus& _status);

  /** Refresh the time since the last RTCM report once a report has been received. */
  void updateReceptionAge() const;
};
}  // namespace tobas::gui::hws
