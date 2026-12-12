// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hardware_setup/network_rtk/rtcm_status_viewer.hpp"

#include <algorithm>
#include <ranges>

#include <QHeaderView>
#include <QLabel>
#include <QVBoxLayout>

#include <tobas_gui_common/constants.hpp>
#include <tobas_qt_tools/font.hpp>
#include <tobas_rqt_bridge/bridge.hpp>

namespace tobas::gui::hws
{
namespace
{
using Column = StatisticsRow::Column;
using enum Column;
}  // namespace

RtcmStatusViewer::RtcmStatusViewer(const rqt::RosQtBridge& _bridge)
{
  age_timer_.setInterval(1000);

  const auto title = new QLabel("RTCM Status");
  title->setFont(qt::makeFont(cmn::kSubTitlePointSize, QFont::Bold));

  empty_state_ = new qt::AnimatedStatusLabel();

  table_ = new QTreeWidget();
  table_->setColumnCount(magic_enum::enum_count<Column>());
  table_->setHeaderLabels(
    { "GNSS / RTCM Type", "Last Station", "Received", "Used", "Not Used", "Usage Unknown", "Errors", "Last Received" });
  table_->setUniformRowHeights(true);                        // Assume all rows have the same height to speed up layout.
  table_->setAlternatingRowColors(true);                     // Shade alternate rows to make values easier to scan.
  table_->setSelectionMode(QAbstractItemView::NoSelection);  // Disable row selection.
  table_->setFocusPolicy(Qt::NoFocus);                       // Do not show a focus marker on rows.

  // Size the statistics columns to the widest heading and give the remaining width to the name column.
  const auto header = table_->header();
  auto statistics_width = header->minimumSectionSize();
  for (int column = kName + 1; column < header->count(); ++column) {
    statistics_width = std::max(statistics_width, header->sectionSizeHint(column));
  }
  header->setStretchLastSection(false);
  header->setDefaultSectionSize(statistics_width);
  header->setSectionResizeMode(QHeaderView::Fixed);
  header->setSectionResizeMode(kName, QHeaderView::Stretch);
  header->setSectionsMovable(false);  // Keep columns in their defined order.

  // Describe how to read each column in the header tooltips.
  const auto header_item = table_->headerItem();
  header_item->setToolTip(kName, "Expand a GNSS category to see its RTCM message types and subtypes.");
  header_item->setToolTip(kStation, "Reference station ID in the latest report for this row, when available.");
  header_item->setToolTip(kReceived, "Status reports received by the GCS since connecting.");
  header_item->setToolTip(kUsed, "Reports for messages marked as used by the GNSS receiver.");
  header_item->setToolTip(kNotUsed, "Reports for messages marked as not used by the GNSS receiver.");
  header_item->setToolTip(kUnknownUsage, "Reports that do not indicate whether the receiver used the message.");
  header_item->setToolTip(kErrors, "Reports flagged as erroneous by the GNSS receiver.");
  header_item->setToolTip(kLastReceived, "Time since the GCS received the latest report for this row.");

  // Layout
  const auto cols = new QHBoxLayout();
  cols->addWidget(title, 0, Qt::AlignLeft);
  cols->addWidget(empty_state_, 0, Qt::AlignRight);

  const auto rows = new QVBoxLayout(this);
  rows->setContentsMargins(0, 0, 0, 0);
  rows->addLayout(cols, 0);
  rows->addWidget(table_, 1);

  // Connection
  connect(&age_timer_, &QTimer::timeout, this, &self::updateReceptionAges);
  connect(&_bridge, &rqt::RosQtBridge::gnssReceived, this, &self::gnssCb, Qt::QueuedConnection);
  connect(&_bridge, &rqt::RosQtBridge::rtcmStatusReceived, this, &self::rtcmStatusCb, Qt::QueuedConnection);
}

void RtcmStatusViewer::setConnected(bool _connected)
{
  connected_ = _connected;
  has_gnss_fix_ = false;
  reset();
}

void RtcmStatusViewer::reset()
{
  age_timer_.stop();

  total_ = {};
  categories_ = {};

  updateEmptyState();
  table_->clear();

  // Show zero counts in the summary rows before the first RTCM packet arrives.
  if (connected_) {
    total_.item = addSummaryRow("Total");
    constexpr std::array names{
      "GPS", "GLONASS", "Galileo", "BeiDou", "QZSS", "NavIC", "SBAS", "Common", "Other",
    };
    static_assert(names.size() == categories_.size());
    for (const auto& [category, name] : std::views::zip(categories_, names)) {
      category.total.item = addSummaryRow(name);
      category.total.item->setChildIndicatorPolicy(QTreeWidgetItem::ShowIndicator);
    }
  }
}

RtcmStatusViewer::CategoryIndex RtcmStatusViewer::classifyMessage(uint16_t _type)
{
  struct MessageRange
  {
    uint16_t first;
    uint16_t last;
    CategoryIndex category;
  };

  // RTCM 3 message allocations documented by the International GNSS Service and BKG.
  constexpr MessageRange ranges[]{
    { 1001, 1004, kGps },     { 1005, 1008, kCommon },  { 1009, 1012, kGlonass }, { 1013, 1013, kCommon },
    { 1019, 1019, kGps },     { 1020, 1020, kGlonass }, { 1033, 1033, kCommon },  { 1041, 1041, kNavic },
    { 1042, 1042, kBeidou },  { 1043, 1043, kSbas },    { 1044, 1044, kQzss },    { 1045, 1046, kGalileo },
    { 1057, 1062, kGps },     { 1063, 1068, kGlonass }, { 1071, 1077, kGps },     { 1081, 1087, kGlonass },
    { 1091, 1097, kGalileo }, { 1101, 1107, kSbas },    { 1111, 1117, kQzss },    { 1121, 1127, kBeidou },
    { 1131, 1137, kNavic },   { 1230, 1230, kGlonass },
  };
  for (const auto& range : ranges) {
    if (_type >= range.first && _type <= range.last) {
      return range.category;
    }
  }
  return kOther;
}

QTreeWidgetItem* RtcmStatusViewer::addSummaryRow(const QString& _name)
{
  return new QTreeWidgetItem(table_, { _name, "—", "0", "0", "0", "0", "0", "—" });
}

void RtcmStatusViewer::updateEmptyState()
{
  if (total_.received > 0) {
    empty_state_->setStatus("", false);
    return;
  }

  QString text;
  if (!connected_) {
    text = "Unavailable";
  }
  else if (!has_gnss_fix_) {
    text = "Waiting for GNSS Fix";
  }
  else {
    text = "Waiting for RTCM";
  }

  empty_state_->setStatus(text, connected_);
}

void RtcmStatusViewer::updateReceptionAges()
{
  total_.updateReceptionAge();
  for (const auto& category : categories_) {
    category.total.updateReceptionAge();
    for (const auto& [type, message] : category.messages) {
      message.updateReceptionAge();
    }
  }
}

void RtcmStatusViewer::gnssCb(const tobas_msgs::Gnss::ConstSharedPtr& _gnss)
{
  const auto has_fix = _gnss->fix_type >= tobas_msgs::msg::Gnss::FIX_2D;
  if (connected_ && has_fix != has_gnss_fix_) {
    has_gnss_fix_ = has_fix;
    updateEmptyState();
  }
}

void RtcmStatusViewer::rtcmStatusCb(const RtcmStatus::ConstSharedPtr& _status)
{
  if (!connected_) {
    return;
  }

  // Update the overall total and the total for this message category.
  total_.record(*_status);
  auto& category = categories_[classifyMessage(_status->message_type)];
  category.total.record(*_status);

  // Reevaluate the waiting message once RTCM reception begins.
  if (total_.received == 1) {
    updateEmptyState();
  }

  // Create the detail row when this message type and subtype are first reported.
  const auto [it, inserted] = category.messages.try_emplace({ _status->message_type, _status->message_subtype });
  auto& message = it->second;
  if (inserted) {
    const auto msg_type_unknown = _status->message_type == RtcmStatus::UNKNOWN_VALUE;
    auto type = msg_type_unknown ? QString("Unknown Type") : QString::number(_status->message_type);
    if (_status->message_subtype != RtcmStatus::UNKNOWN_VALUE) {
      type += QString(".%1").arg(_status->message_subtype);
    }
    message.item = new QTreeWidgetItem(category.total.item, { type });
    if (category.messages.size() == 1) {
      category.total.item->setExpanded(true);
    }
  }
  message.record(*_status);

  if (!age_timer_.isActive()) {
    age_timer_.start();
  }
}
}  // namespace tobas::gui::hws
