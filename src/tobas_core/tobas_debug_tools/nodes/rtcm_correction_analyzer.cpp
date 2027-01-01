// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <map>
#include <optional>
#include <span>
#include <sstream>

#include <tobas_node/node.hpp>
#include <tobas_ntrip_client/rtcm_scanner.hpp>
#include <tobas_real_common/ros_interface.hpp>
#include <tobas_ros2_tools/qos.hpp>

#include <tobas_real_msgs/msg/rtcm_packet.hpp>

using namespace std::chrono_literals;

namespace tobas
{
namespace
{
struct RtcmMessageKey
{
  uint16_t type;
  std::optional<uint16_t> station_id;

  auto operator<=>(const RtcmMessageKey&) const = default;
};

/** Identify messages that place the reference station ID (DF003) immediately after the message type. */
bool hasReferenceStationId(uint16_t _type)
{
  const bool is_msm = _type >= 1071 && _type <= 1137 && _type % 10 >= 1 && _type % 10 <= 7;
  return (_type >= 1001 && _type <= 1013) || _type == 1033 || is_msm || _type == 1230;
}

/** Validate one RTCM frame and read the fields used to group it. */
std::optional<RtcmMessageKey> readMessageKey(std::span<const uint8_t> _data)
{
  // Require one complete RTCM frame with a valid CRC24Q checksum per ROS message.
  ntrip::RtcmScanner scanner;
  for (const auto byte : _data) {
    scanner.update(byte);
    if (scanner.state() == ntrip::RtcmScanner::kPreamble) {
      return std::nullopt;
    }
    if (scanner.state() == ntrip::RtcmScanner::kDone) {
      break;
    }
  }
  if (scanner.messageLength() != _data.size() || !scanner.hasValidChecksum()) {
    return std::nullopt;
  }

  // Read only the RTCM payload. Its 12-bit message type spans the first two bytes.
  const std::span payload(scanner.getPayload(), scanner.getChecksum());
  if (payload.size() < 2) {
    return std::nullopt;
  }

  // When present, the 12-bit station ID starts in the low nibble of the second byte.
  RtcmMessageKey key{ .type = static_cast<uint16_t>((payload[0] << 4) | (payload[1] >> 4)), .station_id = std::nullopt };
  if (hasReferenceStationId(key.type)) {
    if (payload.size() < 3) {
      return std::nullopt;
    }
    key.station_id = static_cast<uint16_t>(((payload[1] & 0x0F) << 8) | payload[2]);
  }
  return key;
}
}  // namespace

/** Summarize received RTCM correction frames by message type and reference station. */
class RtcmCorrectionAnalyzerNode : public BaseNode
{
  using self = RtcmCorrectionAnalyzerNode;
  using super = BaseNode;

public:
  explicit RtcmCorrectionAnalyzerNode(const rclcpp::NodeOptions& _options = rclcpp::NodeOptions());

private:
  static constexpr auto kReportPeriod = 5s;

  void report();
  void rtcmCorrectionCb(const tobas_real_msgs::msg::RtcmPacket::ConstSharedPtr& _packet);

  std::map<RtcmMessageKey, size_t> counts_;
  size_t received_count_ = 0;
  size_t invalid_count_ = 0;

  ros2::SubscriberPtr<tobas_real_msgs::msg::RtcmPacket> rtcm_sub_;
  ros2::TimerPtr report_timer_;
};

RtcmCorrectionAnalyzerNode::RtcmCorrectionAnalyzerNode(const rclcpp::NodeOptions& _options)
  : super("rtcm_correction_analyzer", nodeOptions_Default(_options))
{
  rtcm_sub_ =
    createSubscriber(real::topic::kRtcmCorrection, &self::rtcmCorrectionCb, this, ros2::qos::ReliableStreamQoS());
  report_timer_ = createWallTimer(kReportPeriod, &self::report, this);
}

void RtcmCorrectionAnalyzerNode::report()
{
  std::ostringstream summary;
  summary << rtcm_sub_->get_topic_name() << " over " << kReportPeriod.count() << " s | received=" << received_count_
          << " invalid=" << invalid_count_;
  for (const auto& [key, count] : counts_) {
    summary << "\n  type=" << key.type;
    if (key.station_id) {
      summary << " station_id=" << *key.station_id;
    }
    summary << " count=" << count;
  }
  TOBAS_INFO(summary.str());

  counts_.clear();
  received_count_ = 0;
  invalid_count_ = 0;
}

void RtcmCorrectionAnalyzerNode::rtcmCorrectionCb(const tobas_real_msgs::msg::RtcmPacket::ConstSharedPtr& _packet)
{
  ++received_count_;
  if (const auto key = readMessageKey(_packet->data)) {
    ++counts_[*key];
  }
  else {
    ++invalid_count_;
  }
}
}  // namespace tobas

RCLCPP_COMPONENTS_REGISTER_NODE(tobas::RtcmCorrectionAnalyzerNode)
