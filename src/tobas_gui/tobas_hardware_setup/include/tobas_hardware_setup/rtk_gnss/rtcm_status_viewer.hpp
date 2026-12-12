// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <array>
#include <cstddef>
#include <cstdint>
#include <map>
#include <utility>

#include <magic_enum/magic_enum.hpp>

#include <QLabel>
#include <QTimer>
#include <QTreeWidget>
#include <QTreeWidgetItem>
#include <QWidget>

#include <tobas_real_msgs/msg/rtcm_status.hpp>
#include <tobas_rqt_bridge/bridge.hpp>

#include "./statistics_row.hpp"

namespace tobas::gui::hws
{
class RtcmStatusViewer : public QWidget
{
  Q_OBJECT

  using self = RtcmStatusViewer;
  using RtcmStatus = tobas_real_msgs::msg::RtcmStatus;

public:
  explicit RtcmStatusViewer(const rqt::RosQtBridge& _bridge);

  void setConnected(bool _connected);
  void reset();

private:
  enum CategoryIndex : size_t
  {
    kGps,
    kGlonass,
    kGalileo,
    kBeidou,
    kQzss,
    kNavic,
    kSbas,
    kCommon,
    kOther,
  };

  /** RTCM reception statistics for a single message category. */
  struct Category
  {
    StatisticsRow total;                                              ///< Summary row for all messages in this category
    std::map<std::pair<uint16_t, uint16_t>, StatisticsRow> messages;  ///< Detail rows keyed by message type and subtype
  };

  /** Return the category for an RTCM message type. */
  static CategoryIndex classifyMessage(uint16_t _type);

  /** Add a top-level summary row with the given label and zero counts. */
  QTreeWidgetItem* addSummaryRow(const QString& _name);

  bool connected_ = false;
  QTimer age_timer_;

  StatisticsRow total_;
  std::array<Category, magic_enum::enum_count<CategoryIndex>()> categories_;

  QLabel* empty_state_;
  QTreeWidget* table_;

private Q_SLOTS:
  void updateReceptionAges();
  void rtcmStatusCb(const tobas_real_msgs::msg::RtcmStatus::ConstSharedPtr& _status);
};
}  // namespace tobas::gui::hws
