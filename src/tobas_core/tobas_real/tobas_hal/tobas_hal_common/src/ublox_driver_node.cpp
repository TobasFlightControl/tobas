// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_hal_common/ublox_driver_node.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <utility>

#include <tobas_constants/ros.hpp>
#include <tobas_constants/time.hpp>
#include <tobas_ic_drivers/ublox/ubx_types.hpp>
#include <tobas_real_common/ros_interface.hpp>

#include "tobas_hal_common/constants.hpp"

using namespace std::chrono_literals;

namespace tobas::hal
{
namespace
{
/**
 * Convert the UBX fix status into a `tobas_msgs::msg::Gnss` fix type.
 * Dead reckoning and time-only fixes are regarded as no fix.
 */
uint8_t toGnssFixType(ublox::payload::FixType _fix_type, ublox::payload::NAV_PVT::CarrierPhaseRangeSolution _carr_soln)
{
  using ublox::payload::FixType;
  using CarrierPhaseRangeSolution = ublox::payload::NAV_PVT::CarrierPhaseRangeSolution;

  switch (_fix_type) {
    case FixType::FIX_3D:
      switch (_carr_soln) {
        case CarrierPhaseRangeSolution::FIXED:
          return tobas_msgs::msg::Gnss::RTK_FIX;
        case CarrierPhaseRangeSolution::FLOATING:
          return tobas_msgs::msg::Gnss::RTK_FLOAT;
        case CarrierPhaseRangeSolution::NONE:
        default:
          return tobas_msgs::msg::Gnss::FIX_3D;
      }
    case FixType::FIX_2D:
      return tobas_msgs::msg::Gnss::FIX_2D;
    case FixType::NO_FIX:
    case FixType::DEAD_RECKONING_ONLY:
    case FixType::GPS_DEAD_RECKONING_COMBINED:
    case FixType::TIME_ONLY_FIX:
    default:
      return tobas_msgs::msg::Gnss::NO_FIX;
  }
}
}  // namespace

UbloxDriverNode::UbloxDriverNode(
  const std::string& _name,
  std::unique_ptr<ublox::UbxTransport> _transport,
  const rclcpp::NodeOptions& _options)
  : super(_name, nodeOptions_Default(_options))
  , gnss_(std::move(_transport))
  , publish_rtcm_status_(getBoolParam("publish_rtcm_status", false))
{
  if (!initialize()) {
    initialize_timer_ = createWallTimer(kRetryInitializationInterval, &self::initializeTimerCb, this);
  }
}

bool UbloxDriverNode::initialize()
{
  if (!gnss_.initialize()) {
    TOBAS_ERROR("Failed to initialize GNSS driver. Retrying...");
    return false;
  }

  if (!configure()) {
    TOBAS_ERROR("Failed to configure GNSS receiver. Retrying...");
    return false;
  }

  is_received_[ublox::UbxNavId::PVT] = false;
  is_received_[ublox::UbxNavId::COV] = false;

  gnss_pub_ = createPublisher<tobas_msgs::Gnss>(topic::kGnss);

  if (publish_rtcm_status_) {
    rtcm_status_pub_ = createPublisher<tobas_real_msgs::msg::RtcmStatus>(real::topic::kRtcmStatus);
  }

  rtcm_correction_sub_ = createSubscriber(
    real::topic::kRtcmCorrection,
    &self::rtcmCorrectionCb,
    this,
    false,  // Latch
    true,   // Reliable
    100     // Deep enough not to drop the burst of RTCM messages in one epoch
  );

  constexpr auto kMainTimerPeriod = 1ms;
  main_timer_ = createWallTimer(kMainTimerPeriod, &self::mainTimerCb, this);

  return true;
}

bool UbloxDriverNode::configure()
{
  if (!gnss_.configureDynamicsModel(ublox::DynamicsModel::AIRBORNE_2G)) {
    TOBAS_ERROR("Failed to configure dynamics model.");
    return false;
  }

  // Enable GPS + SBAS + QZSS.
  // According to the datasheet, combining multiple main GNSS systems lowers the output frequency
  // while providing only a small accuracy improvement.
  if (!gnss_.enableGps()) {
    TOBAS_ERROR("Failed to enable GPS.");
    return false;
  }
  if (!gnss_.enableSbas()) {
    TOBAS_ERROR("Failed to enable SBAS.");
    return false;
  }
  if (!gnss_.disableGalileo()) {
    TOBAS_ERROR("Failed to disable Galileo.");
    return false;
  }
  if (!gnss_.disableBeiDou()) {
    TOBAS_ERROR("Failed to disable BeiDou.");
    return false;
  }
  if (!gnss_.enableQzss()) {
    TOBAS_ERROR("Failed to enable QZSS.");
    return false;
  }
  if (!gnss_.disableGlonass()) {
    TOBAS_ERROR("Failed to disable GLONASS.");
    return false;
  }

  // Enable messages.
  if (!gnss_.enableMessage(ublox::UbxNavId::PVT, true)) {
    TOBAS_ERROR("Failed to enable UBX-NAV-PVT message.");
    return false;
  }
  if (!gnss_.enableMessage(ublox::UbxNavId::COV, true)) {
    TOBAS_ERROR("Failed to enable UBX-NAV-COV message.");
    return false;
  }

  // Set the coaxial cable length.
  // TODO: Make this configurable from the GUI.
  if (!gnss_.setAntennaLength(1)) {
    TOBAS_ERROR("Failed to set the antenna length.");
    return false;
  }

  // Enable/Disable protocols.
  if (!gnss_.enableProtocol_UBX(true, true)) {
    TOBAS_ERROR("Failed to enable UBX protocol.");
    return false;
  }
  if (!gnss_.enableProtocol_NMEA(false, false)) {
    TOBAS_ERROR("Failed to disable NMEA protocol.");
    return false;
  }
  if (!gnss_.enableProtocol_RTCM3X(true, false)) {  // Only input is needed for RTK.
    TOBAS_ERROR("Failed to disable RTCM3X protocol.");
    return false;
  }
  if (!gnss_.enableProtocol_SPARTN(false)) {
    TOBAS_ERROR("Failed to disable SPARTN protocol.");
    return false;
  }

  // Disable unnecessary interfaces.
  // I2C and UART should already be disabled because D_SEL is off.
  if (!gnss_.enableUsb(false)) {
    TOBAS_ERROR("Failed to disable USB interface.");
    return false;
  }

  // Enable the RTCM input status report for the detected receiver model.
  if (publish_rtcm_status_) {
    switch (gnss_.getModule()) {
      case tobas::ublox::GnssReceiver::Module::ZED_F9P:
        if (!gnss_.enableMessage(tobas::ublox::UbxRxmId::RTCM, true)) {
          TOBAS_ERROR("Failed to enable UBX-RXM-RTCM message.");
          return false;
        }
        break;
      case tobas::ublox::GnssReceiver::Module::ZED_X20P:
        if (!gnss_.enableMessage(tobas::ublox::UbxRxmId::COR, true)) {
          TOBAS_ERROR("Failed to enable UBX-RXM-COR message.");
          return false;
        }
        break;
      default:
        TOBAS_INFO("RTCM message is unavailable.");
        break;
    }
  }

  return true;
}

void UbloxDriverNode::warnUnnecessaryUbxMessage()
{
  const auto cls = gnss_.latestClass();
  const auto id = gnss_.latestId();
  TOBAS_WARN(
    "Unnecessary UBX message received: (Class, ID) = (", static_cast<int>(cls), ", ", static_cast<int>(id), ")");
}

void UbloxDriverNode::rtcmCorrectionCb(const tobas_real_msgs::msg::RtcmPacket::ConstSharedPtr& _rtcm_correction)
{
  if (!gnss_.sendRtcmCorrectionData(_rtcm_correction->data)) {
    TOBAS_WARN_THROTTLE(kTypicalWarnPeriod, "Failed to send RTCM correction data to the GNSS receiver.");
  }
}

void UbloxDriverNode::initializeTimerCb()
{
  if (initialize()) {
    initialize_timer_->cancel();
  }
}

void UbloxDriverNode::mainTimerCb()
{
  if (!gnss_.receiveMessage()) {
    return;
  }

  const auto cur_time = now();
  const auto cls = gnss_.latestClass();
  const auto payload = gnss_.payload();

  if (cls == ublox::UbxClass::NAV) {
    // Cache the navigation payload and mark its message type as received.
    const auto id = static_cast<ublox::UbxNavId>(gnss_.latestId());
    if (id == ublox::UbxNavId::PVT) {
      nav_pvt_.decode(payload);
      is_received_.at(id) = true;
    }
    else if (id == ublox::UbxNavId::COV) {
      nav_cov_.decode(payload);
      is_received_.at(id) = true;
    }
    else {
      warnUnnecessaryUbxMessage();
      return;
    }

    // Publish after all messages have been updated.
    for (const auto& [_, received] : is_received_) {
      if (!received) {
        return;
      }
    }

    // Reset UBX message checker flags.
    for (auto& [_, received] : is_received_) {
      received = false;
    }

    // Create GNSS message.
    auto gnss_msg = std::make_unique<tobas_msgs::Gnss>();

    // Fill time stamp.
    constexpr auto kGnssDelay = 80ms;  // TODO: Measure latency from GNSS epoch to receipt.
    gnss_msg->header.stamp = cur_time - kGnssDelay;

    // Fill position.
    gnss_msg->latitude = nav_pvt_.lat;
    gnss_msg->longitude = nav_pvt_.lon;
    gnss_msg->height_wgs84 = static_cast<double>(nav_pvt_.height) * 1e-3;
    gnss_msg->height_msl = static_cast<double>(nav_pvt_.hMSL) * 1e-3;
    gnss_msg->position_covariance(0, 0) = nav_cov_.posCovEE;   // EE
    gnss_msg->position_covariance(0, 1) = nav_cov_.posCovNE;   // EN
    gnss_msg->position_covariance(0, 2) = -nav_cov_.posCovED;  // EU
    gnss_msg->position_covariance(1, 0) = nav_cov_.posCovNE;   // NE
    gnss_msg->position_covariance(1, 1) = nav_cov_.posCovNN;   // NN
    gnss_msg->position_covariance(1, 2) = -nav_cov_.posCovND;  // NU
    gnss_msg->position_covariance(2, 0) = -nav_cov_.posCovED;  // UE
    gnss_msg->position_covariance(2, 1) = -nav_cov_.posCovND;  // UN
    gnss_msg->position_covariance(2, 2) = nav_cov_.posCovDD;   // UU

    // Fill velocity.
    gnss_msg->ground_speed.x(static_cast<double>(nav_pvt_.velE) * 1e-3);
    gnss_msg->ground_speed.y(static_cast<double>(nav_pvt_.velN) * 1e-3);
    gnss_msg->ground_speed.z(-static_cast<double>(nav_pvt_.velD) * 1e-3);
    gnss_msg->velocity_covariance(0, 0) = nav_cov_.velCovEE;   // EE
    gnss_msg->velocity_covariance(0, 1) = nav_cov_.velCovNE;   // EN
    gnss_msg->velocity_covariance(0, 2) = -nav_cov_.velCovED;  // EU
    gnss_msg->velocity_covariance(1, 0) = nav_cov_.velCovNE;   // NE
    gnss_msg->velocity_covariance(1, 1) = nav_cov_.velCovNN;   // NN
    gnss_msg->velocity_covariance(1, 2) = -nav_cov_.velCovND;  // NU
    gnss_msg->velocity_covariance(2, 0) = -nav_cov_.velCovED;  // UE
    gnss_msg->velocity_covariance(2, 1) = -nav_cov_.velCovND;  // UN
    gnss_msg->velocity_covariance(2, 2) = nav_cov_.velCovDD;   // UU

    // Fill other status.
    gnss_msg->fix_type = toGnssFixType(nav_pvt_.fixType, nav_pvt_.carrSoln);
    gnss_msg->num_satellites_used = nav_pvt_.numSV;

    // Publish GNSS message.
    gnss_pub_->publish(std::move(gnss_msg));
  }
  else if (cls == ublox::UbxClass::RXM) {
    if (!rtcm_status_pub_) {
      warnUnnecessaryUbxMessage();
      return;
    }

    using Status = tobas_real_msgs::msg::RtcmStatus;
    auto status_msg = std::make_unique<Status>();
    status_msg->header.stamp = cur_time;

    const auto id = static_cast<ublox::UbxRxmId>(gnss_.latestId());
    if (id == ublox::UbxRxmId::RTCM) {
      rxm_rtcm_.decode(payload);
      status_msg->error_status = rxm_rtcm_.crcFailed ? Status::ERRONEOUS : Status::ERROR_FREE;
      status_msg->message_used = static_cast<uint8_t>(rxm_rtcm_.msgUsed);
      status_msg->message_type = rxm_rtcm_.crcFailed ? Status::UNKNOWN_VALUE : rxm_rtcm_.msgType;
      status_msg->message_subtype =
        !rxm_rtcm_.crcFailed && rxm_rtcm_.msgType == 4072 ? rxm_rtcm_.subType : Status::UNKNOWN_VALUE;
      status_msg->reference_station_id = rxm_rtcm_.crcFailed ? Status::UNKNOWN_VALUE : rxm_rtcm_.refStation;
    }
    else if (id == ublox::UbxRxmId::COR) {
      rxm_cor_.decode(payload);
      if (rxm_cor_.protocol != ublox::payload::RXM_COR::Protocol::RTCM3) {
        return;
      }
      status_msg->error_status = static_cast<uint8_t>(rxm_cor_.errStatus);
      status_msg->message_used = static_cast<uint8_t>(rxm_cor_.msgUsed);
      status_msg->message_type = rxm_cor_.msgTypeValid ? rxm_cor_.msgType : Status::UNKNOWN_VALUE;
      status_msg->message_subtype = rxm_cor_.msgSubTypeValid ? rxm_cor_.msgSubType : Status::UNKNOWN_VALUE;
      status_msg->reference_station_id = rxm_cor_.correctionId;
    }
    else {
      warnUnnecessaryUbxMessage();
      return;
    }

    rtcm_status_pub_->publish(std::move(status_msg));
  }
  else {
    warnUnnecessaryUbxMessage();
    return;
  }
}
}  // namespace tobas::hal
