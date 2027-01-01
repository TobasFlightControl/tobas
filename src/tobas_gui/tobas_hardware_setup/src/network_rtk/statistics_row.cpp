// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_setup/network_rtk/statistics_row.hpp"

namespace tobas::gui::hws
{
void StatisticsRow::record(const tobas_real_msgs::msg::RtcmStatus& _status)
{
  using RtcmStatus = tobas_real_msgs::msg::RtcmStatus;

  last_received.start();

  ++received;
  used += _status.message_used == RtcmStatus::USED;
  not_used += _status.message_used == RtcmStatus::NOT_USED;
  errors += _status.error_status == RtcmStatus::ERRONEOUS;

  const auto station_unknown = _status.reference_station_id == RtcmStatus::UNKNOWN_VALUE;
  item->setText(kStation, station_unknown ? QString("—") : QString::number(_status.reference_station_id));
  item->setText(kReceived, QString::number(received));
  item->setText(kUsed, QString::number(used));
  item->setText(kNotUsed, QString::number(not_used));
  item->setText(kUnknownUsage, QString::number(received - used - not_used));
  item->setText(kErrors, QString::number(errors));

  updateReceptionAge();
}

void StatisticsRow::updateReceptionAge() const
{
  if (last_received.isValid()) {
    item->setText(kLastReceived, QString("%1 s ago").arg(last_received.elapsed() / 1000));
  }
}
}  // namespace tobas::gui::hws
