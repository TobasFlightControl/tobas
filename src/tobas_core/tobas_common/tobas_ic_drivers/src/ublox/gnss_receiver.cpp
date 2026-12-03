// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ic_drivers/ublox/gnss_receiver.hpp"

#include <cassert>
#include <cstring>
#include <memory>
#include <mutex>
#include <optional>
#include <utility>
#include <vector>

using namespace std::chrono_literals;
namespace ch = std::chrono;

namespace tobas::ublox
{
namespace
{
size_t spliceMemory(uint8_t* _dest, const void* _src, size_t _size, size_t _dest_offset)
{
  std::memmove(_dest + _dest_offset, _src, _size);
  return _dest_offset + _size;
}
}  // namespace

GnssReceiver::GnssReceiver(std::unique_ptr<UbxTransport> _transport)
  : transport_(std::move(_transport)), scan_rate_(50us)
{
  assert(transport_);
}

bool GnssReceiver::initialize()
{
  if (!transport_->initialize()) {
    return false;
  }

  const auto version = pollVersion();
  if (!version) {
    std::cerr << version.error() << '\n';
    return false;
  }

  module_.reset();
  uint16_t default_meas_freq;  // [Hz]

  if (version->moduleId == "ZED-F9P") {
    module_ = Module::ZED_F9P;
    default_meas_freq = 20;
  }
  else if (version->moduleId == "ZED-X20P") {
    module_ = Module::ZED_X20P;
    default_meas_freq = 25;
  }
  else {
    std::cerr << "Unsupported GNSS module: " << version->moduleId << '\n';
    return false;
  }

  if (!configureMeasurementRate(1000 / default_meas_freq)) {
    std::cerr << "Failed to set the measurement rate to " << default_meas_freq << " Hz.\n";
    return false;
  }

  return true;
}

bool GnssReceiver::update(bool _blocking)
{
  scanner_.reset();

  // In non-blocking mode, check for a message start before waiting for a complete message.
  if (!_blocking) {
    // Poll for one byte only when the receive queue is empty.
    if (rx_queue_.empty() && transfer(nullptr, 1) < 0) {
      return false;
    }

    // Search queued bytes for the first sync byte, discarding preceding idle or unrelated data.
    while (!rx_queue_.empty() && scanner_.state() == UbxScanner::kSync1) {
      scanner_.update(rx_queue_.front());
      rx_queue_.pop_front();
    }

    // Return if the available data contains no message start.
    if (scanner_.state() == UbxScanner::kSync1) {
      return false;
    }
  }

  // Continue receiving until one complete message has been scanned.
  scan_rate_.start();
  while (scanner_.state() != UbxScanner::kDone) {
    const auto data = receiveByte();
    if (data) {
      scanner_.update(*data);
    }
    scan_rate_.sleep();
  }

  // Validate the sync bytes and checksum before exposing the message.
  if (!verifyMessage()) {
    return false;
  }

  return true;
}

GnssReceiver::Module GnssReceiver::getModule() const
{
  return *module_;
}

bool GnssReceiver::registerRtcmCorrectionData(const std::vector<uint8_t>& _data)
{
  const auto observation = parseRtcmObservation(_data);
  if (observation && observation->more_messages_follow) {
    if (!gnss_enabled_[static_cast<size_t>(observation->gnss)]) {
      return true;
    }
  }

  return transfer(_data.data(), _data.size()) >= 0;
}

bool GnssReceiver::enableMessage(UbxNavId _id, bool _enable)
{
  return enableMessage(UbxClass::NAV, static_cast<uint8_t>(_id), _enable);
}

bool GnssReceiver::enableMessage(UbxRxmId _id, bool _enable)
{
  return enableMessage(UbxClass::RXM, static_cast<uint8_t>(_id), _enable);
}

bool GnssReceiver::enableMessage(UbxClass _cls, uint8_t _id, bool _enable)
{
  constexpr char kNotImplemented[] = "Not implemented.\n";
  constexpr char kNotReceivable[] = "Not receivable.\n";

  struct MsgOutIds
  {
    uint16_t spi;
    uint16_t uart1;
  } msgout_ids;

  switch (_cls) {
    case UbxClass::ACK: {
      std::cerr << kNotReceivable;
      return false;
    }
    case UbxClass::CFG: {
      std::cerr << kNotReceivable;
      return false;
    }
    case UbxClass::INF: {
      std::cerr << kNotImplemented;  // TODO
      return false;
    }
    case UbxClass::LOG: {
      std::cerr << kNotImplemented;  // TODO
      return false;
    }
    case UbxClass::MGA: {
      std::cerr << kNotImplemented;  // TODO
      return false;
    }
    case UbxClass::MON: {
      std::cerr << kNotImplemented;  // TODO
      return false;
    }
    case UbxClass::NAV: {
      switch (static_cast<UbxNavId>(_id)) {
        case UbxNavId::CLOCK:
          msgout_ids = { 0x069, 0x066 };  // CFG-MSGOUT-UBX_NAV_CLOCK: SPI, UART1
          break;
        case UbxNavId::COV:
          msgout_ids = { 0x087, 0x084 };  // CFG-MSGOUT-UBX_NAV_COV: SPI, UART1
          break;
        case UbxNavId::DOP:
          msgout_ids = { 0x03C, 0x039 };  // CFG-MSGOUT-UBX_NAV_DOP: SPI, UART1
          break;
        case UbxNavId::EOE:
          msgout_ids = { 0x163, 0x160 };  // CFG-MSGOUT-UBX_NAV_EOE: SPI, UART1
          break;
        case UbxNavId::GEOFENCE:
          msgout_ids = { 0x0A5, 0x0A2 };  // CFG-MSGOUT-UBX_NAV_GEOFENCE: SPI, UART1
          break;
        case UbxNavId::HPPOSECEF:
          msgout_ids = { 0x032, 0x02F };  // CFG-MSGOUT-UBX_NAV_HPPOSECEF: SPI, UART1
          break;
        case UbxNavId::HPPOSLLH:
          msgout_ids = { 0x037, 0x034 };  // CFG-MSGOUT-UBX_NAV_HPPOSLLH: SPI, UART1
          break;
        case UbxNavId::ODO:
          msgout_ids = { 0x082, 0x07F };  // CFG-MSGOUT-UBX_NAV_ODO: SPI, UART1
          break;
        case UbxNavId::ORB:
          msgout_ids = { 0x014, 0x011 };  // CFG-MSGOUT-UBX_NAV_ORB: SPI, UART1
          break;
        case UbxNavId::PL:
          msgout_ids = { 0x419, 0x416 };  // CFG-MSGOUT-UBX_NAV_PL: SPI, UART1
          break;
        case UbxNavId::POSECEF:
          msgout_ids = { 0x028, 0x025 };  // CFG-MSGOUT-UBX_NAV_POSECEF: SPI, UART1
          break;
        case UbxNavId::POSLLH:
          msgout_ids = { 0x02D, 0x02A };  // CFG-MSGOUT-UBX_NAV_POSLLH: SPI, UART1
          break;
        case UbxNavId::PVT:
          msgout_ids = { 0x00A, 0x007 };  // CFG-MSGOUT-UBX_NAV_PVT: SPI, UART1
          break;
        case UbxNavId::RELPOSNED:
          msgout_ids = { 0x091, 0x08E };  // CFG-MSGOUT-UBX_NAV_RELPOSNED: SPI, UART1
          break;
        case UbxNavId::RESETODO:
          std::cerr << kNotReceivable;
          return false;
        case UbxNavId::SAT:
          msgout_ids = { 0x019, 0x016 };  // CFG-MSGOUT-UBX_NAV_SAT: SPI, UART1
          break;
        case UbxNavId::SBAS:
          msgout_ids = { 0x06E, 0x06B };  // CFG-MSGOUT-UBX_NAV_SBAS: SPI, UART1
          break;
        case UbxNavId::SIG:
          msgout_ids = { 0x349, 0x346 };  // CFG-MSGOUT-UBX_NAV_SIG: SPI, UART1
          break;
        case UbxNavId::SLAS:
          msgout_ids = { 0x33A, 0x337 };  // CFG-MSGOUT-UBX_NAV_SLAS: SPI, UART1
          break;
        case UbxNavId::STATUS:
          msgout_ids = { 0x01E, 0x01B };  // CFG-MSGOUT-UBX_NAV_STATUS: SPI, UART1
          break;
        case UbxNavId::SVIN:
          msgout_ids = { 0x08C, 0x089 };  // CFG-MSGOUT-UBX_NAV_SVIN: SPI, UART1
          break;
        case UbxNavId::TIMEBDS:
          msgout_ids = { 0x055, 0x052 };  // CFG-MSGOUT-UBX_NAV_TIMEBDS: SPI, UART1
          break;
        case UbxNavId::TIMEGAL:
          msgout_ids = { 0x05A, 0x057 };  // CFG-MSGOUT-UBX_NAV_TIMEGAL: SPI, UART1
          break;
        case UbxNavId::TIMEGLO:
          msgout_ids = { 0x050, 0x04D };  // CFG-MSGOUT-UBX_NAV_TIMEGLO: SPI, UART1
          break;
        case UbxNavId::TIMEGPS:
          msgout_ids = { 0x04B, 0x048 };  // CFG-MSGOUT-UBX_NAV_TIMEGPS: SPI, UART1
          break;
        case UbxNavId::TIMELS:
          msgout_ids = { 0x064, 0x061 };  // CFG-MSGOUT-UBX_NAV_TIMELS: SPI, UART1
          break;
        case UbxNavId::TIMEQZSS:
          msgout_ids = { 0x38A, 0x387 };  // CFG-MSGOUT-UBX_NAV_TIMEQZSS: SPI, UART1
          break;
        case UbxNavId::TIMEUTC:
          msgout_ids = { 0x05F, 0x05C };  // CFG-MSGOUT-UBX_NAV_TIMEUTC: SPI, UART1
          break;
        case UbxNavId::VELECEF:
          msgout_ids = { 0x041, 0x03E };  // CFG-MSGOUT-UBX_NAV_VELECEF: SPI, UART1
          break;
        case UbxNavId::VELNED:
          msgout_ids = { 0x046, 0x043 };  // CFG-MSGOUT-UBX_NAV_VELNED: SPI, UART1
          break;
        default:
          std::cerr << kNotImplemented;  // TODO
          return false;
      }

      break;
    }
    case UbxClass::NAV2: {
      std::cerr << kNotImplemented;  // TODO
      return false;
    }
    case UbxClass::RXM: {
      switch (static_cast<UbxRxmId>(_id)) {
        case UbxRxmId::RTCM:
          msgout_ids = { 0x26C, 0x269 };  // CFG-MSGOUT-UBX_RXM_RTCM: SPI, UART1
          break;
        case UbxRxmId::COR:
        case UbxRxmId::MEASX:
        case UbxRxmId::PMP:
        case UbxRxmId::PMREQ:
        case UbxRxmId::QZSSL6:
        case UbxRxmId::RAWX:
        case UbxRxmId::RLM:
        case UbxRxmId::SFRBX:
        case UbxRxmId::SPARTN:
        case UbxRxmId::SPARTNKEY:
        default:
          std::cerr << kNotImplemented;  // TODO
          return false;
      }

      break;
    }
    case UbxClass::SEC: {
      std::cerr << kNotImplemented;  // TODO
      return false;
    }
    case UbxClass::TIM: {
      std::cerr << kNotImplemented;  // TODO
      return false;
    }
    case UbxClass::UPD: {
      std::cerr << kNotImplemented;  // TODO
      return false;
    }
    default: {
      std::cerr << "Invalid UBX class type: " << std::hex << static_cast<int>(_cls) << '\n';
      return false;
    }
  }

  uint16_t item_id;

  switch (transport_->interface()) {
    case UbxTransport::Interface::SPI:
      item_id = msgout_ids.spi;
      break;
    case UbxTransport::Interface::UART:
      item_id = msgout_ids.uart1;
      break;
    default:
      return false;
  }

  CfgValSet<uint8_t, 1> cfg;
  cfg.data[0].key = configKeyID(CfgSize::ONE_BYTE, CfgGroup::MSGOUT, item_id);
  cfg.data[0].value = _enable ? 1 : 0;  // Maximum rate if enabled.

  return configure(UbxCfgId::VALSET, &cfg, sizeof(cfg));
}

bool GnssReceiver::configureDynamicsModel(DynamicsModel _model)
{
  // CFG-NAVSPG-DYNMODEL
  return cfgValSet<uint8_t>(CfgSize::ONE_BYTE, CfgGroup::NAVSPG, 0x21, static_cast<uint8_t>(_model));
}

bool GnssReceiver::configureMeasurementRate(uint16_t _period_ms)
{
  // CFG-RATE-MEAS
  return cfgValSet<uint16_t>(CfgSize::TWO_BYTES, CfgGroup::RATE, 0x01, _period_ms);
}

bool GnssReceiver::enableGps()
{
  // Enable GPS.
  if (!enableGps(true)) {
    std::cerr << "Failed to enable GPS.\n";
    return false;
  }

  // Enable L1 band.
  if (!enableGpsL1()) {
    std::cerr << "Failed to enable GPS L1.\n";
    return false;
  }

  switch (*module_) {
    case Module::ZED_F9P:
      // Try to enable L2 band.
      if (enableGpsL2()) {
        std::cout << "GPS L1/L2 has been enabled.\n";
        return true;
      }
      // Try to enable L5 band.
      if (enableGpsL5()) {
        std::cout << "GPS L1/L5 has been enabled.\n";
        return true;
      }
      std::cerr << "Failed to enable either GPS L2 or L5 bands.\n";
      return false;
    case Module::ZED_X20P:
      if (!enableGpsL2() || !enableGpsL5()) {
        std::cerr << "Failed to enable GPS L2/L5.\n";
        return false;
      }
      std::cout << "GPS L1/L2/L5 has been enabled.\n";
      return true;
    default:
      std::cerr << "Unsupported GNSS module.\n";
      return false;
  }
}

bool GnssReceiver::disableGps()
{
  return enableGps(false);
}

bool GnssReceiver::enableSbas()
{
  // Enable SBAS.
  if (!enableSbas(true)) {
    std::cerr << "Failed to enable SBAS.\n";
    return false;
  }

  // Enable L1 band.
  if (!enableSbasL1()) {
    std::cerr << "Failed to enable SBAS L1.\n";
    return false;
  }

  return true;
}

bool GnssReceiver::disableSbas()
{
  return enableSbas(false);
}

bool GnssReceiver::enableGalileo()
{
  // Enable Galileo.
  if (!enableGalileo(true)) {
    std::cerr << "Failed to enable Galileo.\n";
    return false;
  }

  // Enable E1 band.
  if (!enableGalileoE1()) {
    std::cerr << "Failed to enable Galileo E1.\n";
    return false;
  }

  switch (*module_) {
    case Module::ZED_F9P:
      // Try to enable E5b band.
      if (enableGalileoE5b()) {
        std::cout << "Galileo E1/E5b has been enabled.\n";
        return true;
      }
      // Try to enable E5a band.
      if (enableGalileoE5a()) {
        std::cout << "Galileo E1/E5a has been enabled.\n";
        return true;
      }
      std::cerr << "Failed to enable either Galileo E5b or E5a bands.\n";
      return false;
    case Module::ZED_X20P:
      if (!enableGalileoE5a() || !enableGalileoE6()) {
        std::cerr << "Failed to enable Galileo E5a/E6.\n";
        return false;
      }
      std::cout << "Galileo E1/E5a/E6 has been enabled.\n";
      return true;
    default:
      std::cerr << "Unsupported GNSS module.\n";
      return false;
  }
}

bool GnssReceiver::disableGalileo()
{
  return enableGalileo(false);
}

bool GnssReceiver::enableBeiDou()
{
  // Enable BeiDou.
  if (!enableBeiDou(true)) {
    std::cerr << "Failed to enable BeiDou.\n";
    return false;
  }

  // Enable B1I band.
  if (!enableBeiDouB1I()) {
    std::cerr << "Failed to enable BeiDou B1I.\n";
    return false;
  }

  switch (*module_) {
    case Module::ZED_F9P:
      // Try to enable B2I band.
      if (enableBeiDouB2I()) {
        std::cout << "BeiDou B1I/B2I has been enabled.\n";
        return true;
      }
      // Try to enable B2a band.
      if (enableBeiDouB2a()) {
        std::cout << "BeiDou B1I/B2a has been enabled.\n";
        return true;
      }
      std::cerr << "Failed to enable either BeiDou B2I or B2a bands.\n";
      return false;
    case Module::ZED_X20P:
      if (!enableBeiDouB1C() || !enableBeiDouB2a() || !enableBeiDouB3I()) {
        std::cerr << "Failed to enable BeiDou B1C/B2a/B3I.\n";
        return false;
      }
      std::cout << "BeiDou B1I/B1C/B2a/B3I has been enabled.\n";
      return true;
    default:
      std::cerr << "Unsupported GNSS module.\n";
      return false;
  }
}

bool GnssReceiver::disableBeiDou()
{
  return enableBeiDou(false);
}

bool GnssReceiver::enableQzss()
{
  // Enable QZSS.
  if (!enableQzss(true)) {
    std::cerr << "Failed to enable QZSS.\n";
    return false;
  }

  // Enable L1 band.
  if (!enableQzssL1()) {
    std::cerr << "Failed to enable QZSS L1.\n";
    return false;
  }

  switch (*module_) {
    case Module::ZED_F9P:
      // Try to enable L2 band.
      if (enableQzssL2()) {
        std::cout << "QZSS L1/L2 has been enabled.\n";
        return true;
      }
      // Try to enable L5 band.
      if (enableQzssL5()) {
        std::cout << "QZSS L1/L5 has been enabled.\n";
        return true;
      }
      std::cerr << "Failed to enable either QZSS L2 or L5 bands.\n";
      return false;
    case Module::ZED_X20P:
      if (!enableQzssL2() || !enableQzssL5()) {
        std::cerr << "Failed to enable QZSS L2/L5.\n";
        return false;
      }
      std::cout << "QZSS L1/L2/L5 has been enabled.\n";
      return true;
    default:
      std::cerr << "Unsupported GNSS module.\n";
      return false;
  }
}

bool GnssReceiver::disableQzss()
{
  return enableQzss(false);
}

bool GnssReceiver::enableGlonass()
{
  // Enable GLONASS.
  if (!enableGlonass(true)) {
    std::cerr << "Failed to enable GLONASS.\n";
    return false;
  }

  // Enable L1 band.
  if (!enableGlonassL1()) {
    std::cerr << "Failed to enable GLONASS L1.\n";
    return false;
  }

  switch (*module_) {
    case Module::ZED_F9P:
      // Try to enable L2 band.
      if (enableGlonassL2()) {
        std::cout << "GLONASS L1/L2 has been enabled.\n";
        return true;
      }
      std::cout << "GLONASS L1 has been enabled.\n";
      return true;
    case Module::ZED_X20P:
      // Try to enable L2 band.
      if (enableGlonassL2()) {
        std::cout << "GLONASS L1/L2 has been enabled.\n";
        return true;
      }
      std::cout << "GLONASS L1 has been enabled.\n";
      return true;
    default:
      std::cerr << "Unsupported GNSS module.\n";
      return false;
  }
}

bool GnssReceiver::disableGlonass()
{
  return enableGlonass(false);
}

bool GnssReceiver::enableNavIc()
{
  // Enable NavIC.
  if (!enableNavIc(true)) {
    std::cerr << "Failed to enable NavIC.\n";
    return false;
  }

  // Enable L5 band.
  if (!enableNavIcL5()) {
    std::cerr << "Failed to enable NavIC L5.\n";
    return false;
  }

  std::cout << "NavIC L5 has been enabled.\n";
  return true;
}

bool GnssReceiver::disableNavIc()
{
  return enableNavIc(false);
}

bool GnssReceiver::enableProtocol_UBX(bool _enable_input, bool _enable_output)
{
  return enableProtoIn(CfgProto::UBX, _enable_input) && enableProtoOut(CfgProto::UBX, _enable_output);
}

bool GnssReceiver::enableProtocol_NMEA(bool _enable_input, bool _enable_output)
{
  return enableProtoIn(CfgProto::NMEA, _enable_input) && enableProtoOut(CfgProto::NMEA, _enable_output);
}

bool GnssReceiver::enableProtocol_RTCM3X(bool _enable_input, bool _enable_output)
{
  return enableProtoIn(CfgProto::RTCM3X, _enable_input) && enableProtoOut(CfgProto::RTCM3X, _enable_output);
}

bool GnssReceiver::enableProtocol_SPARTN(bool _enable_input)
{
  return enableProtoIn(CfgProto::SPARTN, _enable_input);
}

bool GnssReceiver::setAntennaLength(uint8_t _length_m)
{
  constexpr uint8_t kRG174CableDelay = 5;  // [ns/m] Coaxial cable delay.

  // CFG-TP-ANT_CABLEDELAY
  return cfgValSet<uint16_t>(CfgSize::TWO_BYTES, CfgGroup::TP, 0x01, _length_m * kRG174CableDelay);
}

bool GnssReceiver::enableUsb(bool _enable)
{
  // CFG-USB-ENABLED
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::USB, 0x01, _enable);
}

template <typename T>
bool GnssReceiver::cfgValSet(CfgSize _size, CfgGroup _group, uint16_t _id, T _value)
{
  CfgValSet<T, 1> cfg;
  cfg.data[0].key = configKeyID(_size, _group, _id);
  cfg.data[0].value = _value;
  return configure(UbxCfgId::VALSET, &cfg, sizeof(cfg));
}

ssize_t GnssReceiver::transfer(const uint8_t* _data, size_t _length)
{
  // Reuse the receive buffer, growing it only when a larger transfer is requested.
  if (rx_buf_.size() < _length) {
    rx_buf_.resize(_length);
  }

  // Send data synchronously and capture any bytes received during the transfer.
  const auto received = transport_->transfer(_data, rx_buf_.data(), _length);
  if (received < 0) {
    return received;
  }

  // Queue only the received bytes.
  rx_queue_.insert(rx_queue_.end(), rx_buf_.begin(), rx_buf_.begin() + received);
  return received;
}

std::optional<uint8_t> GnssReceiver::receiveByte()
{
  // Poll for one byte only when no previously received data remains.
  if (rx_queue_.empty()) {
    if (transfer(nullptr, 1) <= 0) {
      return std::nullopt;
    }
  }

  // Consume the oldest queued byte.
  assert(rx_queue_.size() > 0);
  const auto byte = rx_queue_.front();
  rx_queue_.pop_front();
  return byte;
}

bool GnssReceiver::sendMessage(UbxClass _cls, uint8_t _id, const void* _msg, uint16_t _size)
{
  // Allocate space for the header, payload, and checksum of this message.
  std::vector<uint8_t> tx_buf(sizeof(UbxHeader) + _size + sizeof(CheckSum));

  UbxHeader header;
  header.sync1 = kUbxSync1;
  header.sync2 = kUbxSync2;
  header.cls = static_cast<uint8_t>(_cls);
  header.id = _id;
  header.length = _size;

  const auto payload_pos = spliceMemory(tx_buf.data(), &header, sizeof(UbxHeader), 0);
  const auto checksum_pos = spliceMemory(tx_buf.data(), _msg, _size, payload_pos);

  const auto ck = computeChecksum(tx_buf.data(), checksum_pos);
  const auto message_length = spliceMemory(tx_buf.data(), &ck, sizeof(CheckSum), checksum_pos);

  return transfer(tx_buf.data(), message_length) >= 0;
}

bool GnssReceiver::waitForAcknowledge(UbxClass _cls, uint8_t _id)
{
  payload::ACK_ACK ack;
  payload::ACK_NAK nak;

  const auto cls_str = std::to_string(static_cast<int>(_cls));
  const auto id_str = std::to_string(static_cast<int>(_id));

  constexpr auto kWaitForGnssAck = 1s;
  const auto deadline = ch::steady_clock::now() + kWaitForGnssAck;

  while (ch::steady_clock::now() < deadline) {
    if (!update(true)) {
      return false;
    }

    if (latestClass() != UbxClass::ACK) {
      continue;
    }

    switch (static_cast<UbxAckId>(latestId())) {
      case UbxAckId::ACK:
        ack.decode(payload());

        if (static_cast<UbxClass>(ack.clsID) == _cls && ack.msgID == _id) {
          return true;
        }
        else {
          std::cerr << "An acknowledment message for an unspecified message is received.\n";
          return false;
        }

        break;

      case UbxAckId::NAK:
        nak.decode(payload());

        if (static_cast<UbxClass>(nak.clsID) == _cls && nak.msgID == _id) {
          std::cerr << "Configuration was rejected: (class, id) = (" << cls_str << ", " << id_str << ")\n";
          return false;
        }
        else {
          std::cerr << "A non-acknowledment message for an unspecified message is received.\n";
          return false;
        }

        break;

      default:
        std::cerr << "Unexpected ACK ID: " << static_cast<int>(latestId()) << '\n';
        break;
    }
  }

  std::cerr << "Acknowledment message not received: (class, id) = (" << cls_str << ", " << id_str << ")\n";
  return false;
}

bool GnssReceiver::configure(UbxCfgId _cfg_id, const void* _msg, uint16_t _size)
{
  const auto id = static_cast<uint8_t>(_cfg_id);
  return sendMessage(UbxClass::CFG, id, _msg, _size) && waitForAcknowledge(UbxClass::CFG, id);
}

bool GnssReceiver::verifyMessage() const
{
  // Sync chars
  if (*scanner_.getSync1() != kUbxSync1 || *scanner_.getSync2() != kUbxSync2) {
    std::cerr << "The current message is not UBX format.\n";
    return false;
  }

  // Checksum
  uint8_t CK_A = 0, CK_B = 0;
  for (auto x = scanner_.getClass(); x < scanner_.getChecksumA(); ++x) {
    CK_A += *x;
    CK_B += CK_A;
  }
  if (CK_A != *scanner_.getChecksumA() || CK_B != *scanner_.getChecksumB()) {
    std::cerr << "Checksum failed.\n";
    return false;
  }

  return true;
}

std::expected<payload::MON_VER, std::string> GnssReceiver::pollVersion()
{
  // Poll MON-VER without a request payload.
  if (!sendMessage(UbxClass::MON, static_cast<uint8_t>(UbxMonId::VER), nullptr, 0)) {
    return std::unexpected("Failed to send MON-VER request.");
  }

  while (true) {
    if (!update(true)) {
      return std::unexpected("Failed to receive MON-VER response.");
    }

    // Ignore unrelated UBX messages.
    if (latestClass() != UbxClass::MON || static_cast<UbxMonId>(latestId()) != UbxMonId::VER) {
      continue;
    }

    const auto length = scanner_.messageLength() - kUbxHeaderLength - kUbxChecksumLength;
    payload::MON_VER version(length);
    version.decode(payload());
    return version;
  }
}

bool GnssReceiver::enableGnss(GnssId _gnss, uint16_t _key_id, bool _enable)
{
  if (!cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, _key_id, _enable)) {
    return false;
  }

  gnss_enabled_[static_cast<size_t>(_gnss)] = _enable;
  return true;
}

bool GnssReceiver::enableGps(bool _enable)
{
  // CFG-SIGNAL-GPS_ENA
  return enableGnss(GnssId::GPS, 0x1F, _enable);
}

bool GnssReceiver::enableGpsL1()
{
  // CFG-SIGNAL-GPS_L1CA_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x01, true);
}

bool GnssReceiver::enableGpsL2()
{
  // CFG-SIGNAL-GPS_L2C_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x03, true);
}

bool GnssReceiver::enableGpsL5()
{
  // CFG-SIGNAL-GPS_L5_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x04, true);
}

bool GnssReceiver::enableSbas(bool _enable)
{
  // CFG-SIGNAL-SBAS_ENA
  return enableGnss(GnssId::SBAS, 0x20, _enable);
}

bool GnssReceiver::enableSbasL1()
{
  // CFG-SIGNAL-SBAS_L1CA_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x05, true);
}

bool GnssReceiver::enableGalileo(bool _enable)
{
  // CFG-SIGNAL-GAL_ENA
  return enableGnss(GnssId::GALILEO, 0x21, _enable);
}

bool GnssReceiver::enableGalileoE1()
{
  // CFG-SIGNAL-GAL_E1_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x07, true);
}

bool GnssReceiver::enableGalileoE5b()
{
  // CFG-SIGNAL-GAL_E5B_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x0A, true);
}

bool GnssReceiver::enableGalileoE5a()
{
  // CFG-SIGNAL-GAL_E5A_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x09, true);
}

bool GnssReceiver::enableGalileoE6()
{
  // CFG-SIGNAL-GAL_E6_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x0B, true);
}

bool GnssReceiver::enableBeiDou(bool _enable)
{
  // CFG-SIGNAL-BDS_ENA
  return enableGnss(GnssId::BEIDOU, 0x22, _enable);
}

bool GnssReceiver::enableBeiDouB1I()
{
  // CFG-SIGNAL-BDS_B1_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x0D, true);
}

bool GnssReceiver::enableBeiDouB2I()
{
  // CFG-SIGNAL-BDS_B2_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x0E, true);
}

bool GnssReceiver::enableBeiDouB2a()
{
  // CFG-SIGNAL-BDS_B2A_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x28, true);
}

bool GnssReceiver::enableBeiDouB1C()
{
  // CFG-SIGNAL-BDS_B1C_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x0F, true);
}

bool GnssReceiver::enableBeiDouB3I()
{
  // CFG-SIGNAL-BDS_B3_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x10, true);
}

bool GnssReceiver::enableQzss(bool _enable)
{
  // CFG-SIGNAL-QZSS_ENA
  return enableGnss(GnssId::QZSS, 0x24, _enable);
}

bool GnssReceiver::enableQzssL1()
{
  // CFG-SIGNAL-QZSS_L1CA_ENA
  if (!cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x12, true)) {
    return false;
  }

  // CFG-SIGNAL-QZSS_L1S_ENA
  if (!cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x14, true)) {
    return false;
  }

  return true;
}

bool GnssReceiver::enableQzssL2()
{
  // CFG-SIGNAL-QZSS_L2C_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x15, true);
}

bool GnssReceiver::enableQzssL5()
{
  // CFG-SIGNAL-QZSS_L5_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x17, true);
}

bool GnssReceiver::enableGlonass(bool _enable)
{
  // CFG-SIGNAL-GLO_ENA
  return enableGnss(GnssId::GLONASS, 0x25, _enable);
}

bool GnssReceiver::enableGlonassL1()
{
  // CFG-SIGNAL-GLO_L1_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x18, true);
}

bool GnssReceiver::enableGlonassL2()
{
  // CFG-SIGNAL-GLO_L2_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x1A, true);
}

bool GnssReceiver::enableNavIc(bool _enable)
{
  // CFG-SIGNAL-NAVIC_ENA
  return enableGnss(GnssId::NAVIC, 0x26, _enable);
}

bool GnssReceiver::enableNavIcL5()
{
  // CFG-SIGNAL-NAVIC_L5_ENA
  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, CfgGroup::SIGNAL, 0x1D, true);
}

bool GnssReceiver::enableProtoIn(CfgProto _proto, bool _enable)
{
  CfgGroup group;

  switch (transport_->interface()) {
    case UbxTransport::Interface::SPI:
      group = CfgGroup::SPIINPROT;
      break;
    case UbxTransport::Interface::UART:
      group = CfgGroup::UART1INPROT;
      break;
    default:
      return false;
  }

  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, group, static_cast<uint16_t>(_proto), _enable);
}

bool GnssReceiver::enableProtoOut(CfgProto _proto, bool _enable)
{
  CfgGroup group;

  switch (transport_->interface()) {
    case UbxTransport::Interface::SPI:
      group = CfgGroup::SPIOUTPROT;
      break;
    case UbxTransport::Interface::UART:
      group = CfgGroup::UART1OUTPROT;
      break;
    default:
      return false;
  }

  return cfgValSet<uint8_t>(CfgSize::ONE_BIT, group, static_cast<uint16_t>(_proto), _enable);
}

GnssReceiver::CheckSum GnssReceiver::computeChecksum(const uint8_t* _message, size_t _checksum_pos)
{
  CheckSum ck;
  ck.CK_A = ck.CK_B = 0;

  for (size_t i = kUbxSyncLength; i < _checksum_pos; ++i) {
    ck.CK_A += _message[i];
    ck.CK_B += ck.CK_A;
  }

  return ck;
}

uint32_t GnssReceiver::configKeyID(CfgSize _size, CfgGroup _group, uint16_t _id)
{
  return (static_cast<uint32_t>(_size) << 28) | (static_cast<uint32_t>(_group) << 16) | (_id & 0x0FFF);
}

std::optional<GnssReceiver::RtcmObservation> GnssReceiver::parseRtcmObservation(const std::vector<uint8_t>& _frame)
{
  constexpr uint8_t kRtcmPreamble = 0xD3;
  constexpr size_t kRtcmHeaderLength = 3;  // Preamble and message length
  constexpr size_t kRtcmCrcLength = 3;
  constexpr size_t kMinPayloadLength = 7;  // The message type and the flags read below are in the first 7 bytes.

  // Only a single complete frame can be parsed, so anything else is passed through as is.
  if (_frame.size() < kRtcmHeaderLength + kMinPayloadLength + kRtcmCrcLength || _frame[0] != kRtcmPreamble) {
    return std::nullopt;
  }
  const size_t payload_length = (static_cast<size_t>(_frame[1] & 0x03) << 8) | _frame[2];
  if (_frame.size() != kRtcmHeaderLength + payload_length + kRtcmCrcLength) {
    return std::nullopt;
  }

  const uint8_t* const body = &_frame[kRtcmHeaderLength];
  const auto bit = [body](size_t _pos) { return static_cast<bool>((body[_pos / 8] >> (7 - _pos % 8)) & 1); };
  const auto type = static_cast<uint16_t>((body[0] << 4) | (body[1] >> 4));

  // MSM1-MSM7: 1071-1077 (GPS), 1081-1087 (GLONASS), ..., 1131-1137 (NavIC)
  // The multiple message bit follows the message type (12 bits), the station ID (12 bits) and the epoch time (30 bits).
  if (type >= 1071 && type <= 1137 && type % 10 >= 1 && type % 10 <= 7) {
    constexpr GnssId kMsmGnss[] = {
      GnssId::GPS, GnssId::GLONASS, GnssId::GALILEO, GnssId::SBAS, GnssId::QZSS, GnssId::BEIDOU, GnssId::NAVIC,
    };
    return RtcmObservation{ .gnss = kMsmGnss[(type - 1071) / 10], .more_messages_follow = bit(54) };
  }

  // Legacy RTK observations. The synchronous GNSS flag follows the message type, the station ID and the epoch time
  // (30 bits for GPS, 27 bits for GLONASS).
  if (type >= 1001 && type <= 1004) {
    return RtcmObservation{ .gnss = GnssId::GPS, .more_messages_follow = bit(54) };
  }
  if (type >= 1009 && type <= 1012) {
    return RtcmObservation{ .gnss = GnssId::GLONASS, .more_messages_follow = bit(51) };
  }

  return std::nullopt;
}
}  // namespace tobas::ublox
