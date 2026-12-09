// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <expected>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <tobas_time_tools/rate.hpp>

#include "./ubx_payload.hpp"
#include "./ubx_scanner.hpp"
#include "./ubx_transport.hpp"
#include "./ubx_types.hpp"

namespace tobas::ublox
{
/** A Linux driver of u-blox GNSS receivers using the UBX protocol. */
class GnssReceiver
{
public:
  enum class Module
  {
    ZED_F9P,
    ZED_X20P,
  };

  explicit GnssReceiver(std::unique_ptr<UbxTransport> _transport);

  GnssReceiver(GnssReceiver&& _other) = delete;
  GnssReceiver& operator=(GnssReceiver&& _other) = delete;
  GnssReceiver(const GnssReceiver& _other) = delete;
  GnssReceiver& operator=(const GnssReceiver& _other) = delete;

  bool initialize();

  /**
   * Receive and validate one UBX message, making its metadata and payload available through the getters on success.
   * Unconsumed incoming bytes remain queued for subsequent calls.
   *
   * @param _blocking Wait for a message start if true. Otherwise, check queued bytes and poll once if the queue is empty.
   * @return true if a complete message passes sync-byte and checksum validation; false if no message start is available
   * in non-blocking mode, the initial transport poll fails, or message validation fails.
   *
   * @note After the first sync byte is found, both modes wait for message completion without a timeout.
   * @see latestClass()
   * @see latestId()
   * @see payload()
   */
  bool receiveMessage(bool _blocking = false);

  /**
   * Send RTCM correction data synchronously and unchanged.
   * Queue any data received during the transfer for `receiveMessage()`.
   *
   * @return false if the transport failed to send the data.
   */
  bool sendRtcmCorrectionData(const std::vector<uint8_t>& _data);

  // ===== Configurations =====

  bool enableMessage(UbxNavId _id, bool _enable);
  bool enableMessage(UbxRxmId _id, bool _enable);

  bool configureDynamicsModel(DynamicsModel _model);
  bool configureMeasurementRate(uint16_t _period_ms);

  bool enableGps();
  bool disableGps();

  bool enableSbas();
  bool disableSbas();

  bool enableGalileo();
  bool disableGalileo();

  bool enableBeiDou();
  bool disableBeiDou();

  bool enableQzss();
  bool disableQzss();

  bool enableGlonass();
  bool disableGlonass();

  bool enableNavIc();
  bool disableNavIc();

  bool enableProtocol_UBX(bool _enable_input, bool _enable_output);
  bool enableProtocol_NMEA(bool _enable_input, bool _enable_output);
  bool enableProtocol_RTCM3X(bool _enable_input, bool _enable_output);
  bool enableProtocol_SPARTN(bool _enable_input);

  /** Set the analog transmission delay from the length of the `RF174` cable. */
  bool setAntennaLength(uint8_t _length_m);

  bool enableUsb(bool _enable);

  // ===== Getters =====

  inline UbxClass latestClass() const;
  inline uint8_t latestId() const;

  inline const uint8_t* payload() const;
  inline size_t payloadSize() const;

  inline Module getModule() const;

private:
  const std::unique_ptr<UbxTransport> transport_;
  UbxScanner scanner_;
  tim::Rate scan_rate_;
  std::optional<Module> module_;
  std::vector<uint8_t> rx_buf_;   ///< Reusable receive buffer for transfers
  std::deque<uint8_t> rx_queue_;  ///< Incoming data retained across transfers and messages

  bool enableMessage(UbxClass _cls, uint8_t _id, bool _enable);

  template <typename T>
  bool cfgValSet(cfg_key::Size _size, cfg_key::Group _group, uint16_t _id, T _value);

  /**
   * Transfer data and retain received bytes.
   *
   * @return The received byte count (possibly zero), or -1 on failure.
   */
  ssize_t transfer(const uint8_t* _data, size_t _length);

  /**
   * Receive one queued byte, polling the transport only when the queue is empty.
   *
   * @return The next byte, or std::nullopt if no data is available.
   */
  std::optional<uint8_t> receiveByte();

  bool sendMessage(UbxClass _cls, uint8_t _id, const void* _msg, uint16_t _size);
  bool waitForAcknowledge(UbxClass _cls, uint8_t _id);
  bool configure(UbxCfgId _cfg_id, const void* _msg, uint16_t _size);
  bool verifyMessage() const;

  /** Polls the receiver for version information and waits for the response. */
  std::expected<payload::MON_VER, std::string> pollVersion();

  bool enableGps(bool _enable);
  bool enableGpsL1();
  bool enableGpsL2();
  bool enableGpsL5();

  bool enableSbas(bool _enable);
  bool enableSbasL1();

  bool enableGalileo(bool _enable);
  bool enableGalileoE1();
  bool enableGalileoE5b();
  bool enableGalileoE5a();
  bool enableGalileoE6();

  bool enableBeiDou(bool _enable);
  bool enableBeiDouB1I();
  bool enableBeiDouB2I();
  bool enableBeiDouB2a();
  bool enableBeiDouB1C();
  bool enableBeiDouB3I();

  bool enableQzss(bool _enable);
  bool enableQzssL1();
  bool enableQzssL2();
  bool enableQzssL5();

  bool enableGlonass(bool _enable);
  bool enableGlonassL1();
  bool enableGlonassL2();

  bool enableNavIc(bool _enable);
  bool enableNavIcL5();

  bool enableProtoIn(CfgProto _proto, bool _enable);
  bool enableProtoOut(CfgProto _proto, bool _enable);
};

inline UbxClass GnssReceiver::latestClass() const
{
  return static_cast<UbxClass>(*scanner_.getClass());
}

inline uint8_t GnssReceiver::latestId() const
{
  return *scanner_.getId();
}

inline const uint8_t* GnssReceiver::payload() const
{
  return scanner_.getPayload();
}

inline size_t GnssReceiver::payloadSize() const
{
  return scanner_.messageLength() - (kUbxHeaderLength + kUbxChecksumLength);
}

inline GnssReceiver::Module GnssReceiver::getModule() const
{
  return *module_;
}
}  // namespace tobas::ublox
