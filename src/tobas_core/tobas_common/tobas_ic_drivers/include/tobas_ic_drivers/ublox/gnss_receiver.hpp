// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <sys/types.h>

#include <array>
#include <deque>
#include <expected>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <magic_enum/magic_enum.hpp>

#include <tobas_time_tools/rate.hpp>

#include "./ubx_payload.hpp"
#include "./ubx_scanner.hpp"
#include "./ubx_transport.hpp"

#define PACKED __attribute__((__packed__))  // Struct member variables are contiguous in memory.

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

  enum class UbxClass : uint8_t
  {
    ACK = 0x05,
    CFG = 0x06,
    INF = 0x04,
    LOG = 0x21,
    MGA = 0x13,
    MON = 0x0A,
    NAV = 0x01,
    NAV2 = 0x29,
    RXM = 0x02,
    SEC = 0x27,
    TIM = 0x0D,
    UPD = 0x09,
  };

  /** UBX-ACK */
  enum class UbxAckId : uint8_t
  {
    ACK = 0x01,
    NAK = 0x00,
  };

  /** UBX-CFG */
  enum class UbxCfgId : uint8_t
  {
    VALDEL = 0x8C,
    VALGET = 0x8B,
    VALSET = 0x8A,
  };

  /** UBX-MON */
  enum class UbxMonId : uint8_t
  {
    COMMS = 0x36,  ///< Communication port information
    GNSS = 0x28,   ///< Information message major GNSS selection
    HW = 0x09,     ///< Hardware status
    HW2 = 0x0B,    ///< Extended hardware status
    HW3 = 0x37,    ///< I/O pin status
    IO = 0x02,     ///< I/O system status
    MSGPP = 0x06,  ///< Message parse and process status
    PATCH = 0x27,  ///< Installed patches
    RF = 0x38,     ///< RF information
    RXBUF = 0x07,  ///< Receiver buffer status
    RXR = 0x21,    ///< Receiver status information
    SPAN = 0x31,   ///< Signal characteristics
    SYS = 0x39,    ///< Current system performance information
    TXBUF = 0x08,  ///< Transmitter buffer status
    VER = 0x04,    ///< Receiver and software version
  };

  /** UBX-NAV */
  enum class UbxNavId : uint8_t
  {
    CLOCK = 0x22,      ///< Clock solution
    COV = 0x36,        ///< Covariance matrices
    DOP = 0x04,        ///< Dilution of precision
    EOE = 0x61,        ///< End of epoch
    GEOFENCE = 0x39,   ///< Geofencing status
    HPPOSECEF = 0x13,  ///< High precision position solution in ECEF
    HPPOSLLH = 0x14,   ///< High precision geodetic position solution
    ODO = 0x09,        ///< Odometer solution
    ORB = 0x34,        ///< GNSS orbit database info
    PL = 0x62,         ///< Protection level information
    POSECEF = 0x01,    ///< Position solution in ECEF
    POSLLH = 0x02,     ///< Geodetic position solution
    PVT = 0x07,        ///< Navigation position velocity time solution
    RELPOSNED = 0x3C,  ///< Relative positioning information in NED frame
    RESETODO = 0x10,   ///< Reset odometer
    SAT = 0x35,        ///< Satellite information
    SBAS = 0x32,       ///< SBAS status data
    SIG = 0x43,        ///< Signal information
    SLAS = 0x42,       ///< QZSS L1S SLAS status data
    STATUS = 0x03,     ///< Receiver navigation status
    SVIN = 0x3B,       ///< Survey-in data
    TIMEBDS = 0x24,    ///< BeiDou time solution
    TIMEGAL = 0x25,    ///< Galileo time solution
    TIMEGLO = 0x23,    ///< GLONASS time solution
    TIMEGPS = 0x20,    ///< GPS time solution
    TIMELS = 0x26,     ///< Leap second event information
    TIMEQZSS = 0x27,   ///< QZSS time solution
    TIMEUTC = 0x21,    ///< UTC time solution
    VELECEF = 0x11,    ///< Velocity solution in ECEF
    VELNED = 0x12,     ///< Velocity solution in NED frame
  };

  /** UBX-RXM */
  enum class UbxRxmId : uint8_t
  {
    COR = 0x34,        ///< Differential correction input status
    MEASX = 0x14,      ///< Satellite measurements for RRLP
    PMP = 0x72,        ///< PMP (LBAND) message
    PMREQ = 0x41,      ///< Power management request
    QZSSL6 = 0x73,     ///< QZSS L6 correction message
    RAWX = 0x15,       ///< Multi-GNSS raw measurements
    RLM = 0x59,        ///< Galileo SAR return link message report
    RTCM = 0x32,       ///< RTCM input status
    SFRBX = 0x13,      ///< Broadcast navigation data subframe
    SPARTN = 0x33,     ///< SPARTN input status
    SPARTNKEY = 0x36,  ///< Poll or transfer dynamic SPARTN keys
  };

  /** Constants for CFG-NAVSPG-DYNMODEL */
  enum class DynamicsModel : uint8_t
  {
    PORTABLE = 0,
    STATIONARY = 2,
    PEDESTRIAN = 3,
    AUTOMOTIVE = 4,
    SEA = 5,
    AIRBORNE_1G = 6,
    AIRBORNE_2G = 7,
    AIRBORNE_4G = 8,
    WRIST_WORN_WATCH = 9,
    MOTORBIKE = 10,
    ROBOTIC_LAWN_MOWER = 11,
    E_SCOOTER = 12,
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
   * Send RTCM correction data synchronously and queue any incoming data for `receiveMessage()`.
   * Observations of a GNSS disabled in the receiver are discarded unless they end an epoch.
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

  inline Module getModule() const;

private:
  // ===== UBX configuration key ID components begin here =====

  /** Configuration size identifiers in bits 30:28 of a configuration key ID. */
  enum class CfgSize : uint8_t
  {
    ONE_BIT = 0x01,  ///< Only the LSB is used.
    ONE_BYTE = 0x02,
    TWO_BYTES = 0x03,
    FOUR_BYTES = 0x04,
    EIGHT_BYTES = 0x05,
  };

  /** Configuration group identifiers in bits 23:16 of a configuration key ID. */
  enum class CfgGroup : uint8_t
  {
    BDS = 0x34,           ///< BeiDou System Configuration
    GEOFENCE = 0x24,      ///< Geofencing Configuration
    HW = 0xA3,            ///< Hardware Configuration
    I2C = 0x51,           ///< Configuration of the I2C Interface
    I2CINPROT = 0x71,     ///< Input Protocol Configuration of the I2C Interface
    I2COUTPROT = 0x72,    ///< Output Protocol Configuration of the I2C Interface
    INFMSG = 0x92,        ///< Inf Message Configuration
    LOGFILTER = 0xDE,     ///< Data Logger Configuration
    MOT = 0x25,           ///< Motion Detector Configuration
    MSGOUT = 0x91,        ///< Message Output Configuration
    NAV2 = 0x17,          ///< Secondary output configuration
    NAVHPG = 0x14,        ///< High Precision Navigation Configuration
    NAVSPG = 0x11,        ///< Standard Precision Navigation Configuration
    NMEA = 0x93,          ///< NMEA Protocol Configuration
    ODO = 0x22,           ///< Odometer and Low-Speed Course Over Ground Filter Configuration
    QZSS = 0x37,          ///< QZSS System Configuration
    RATE = 0x21,          ///< Navigation and Measurement Rate Configuration
    RINV = 0xC7,          ///< Remote Inventory
    RTCM = 0x09,          ///< RTCM Protocol Configuration
    SBAS = 0x36,          ///< SBAS Configuration
    SEC = 0xF6,           ///< Security Configuration
    SIGNAL = 0x31,        ///< Satellite Systems (GNSS) Signal Configuration
    SPARTN = 0xA7,        ///< SPARTN Configuration
    SPI = 0x64,           ///< Configuration of the SPI Interface
    SPIINPROT = 0x79,     ///< Input Protocol Configuration of the SPI Interface
    SPIOUTPROT = 0x7A,    ///< Output Protocol Configuration of the SPI Interface
    TMODE = 0x03,         ///< Time Mode Configuration
    TP = 0x05,            ///< Timepulse Configuration
    TXREADY = 0xA2,       ///< Tx-Ready Configuration
    URART1 = 0x52,        ///< Configuration of the UART1 Interface
    UART1INPROT = 0x73,   ///< Input Protocol Configuration of the UART1 Interface
    UART1OUTPROT = 0x74,  ///< Output Protocol Configuration of the UART1 Interface
    URART2 = 0x53,        ///< Configuration of the UART2 Interface
    UART2INPROT = 0x75,   ///< Input Protocol Configuration of the UART2 Interface
    UART2OUTPROT = 0x76,  ///< Output Protocol Configuration of the UART2 Interface
    USB = 0x65,           ///< Configuration of the USB Interface
    USBINPROT = 0x77,     ///< Input Protocol Configuration of the USB Interface
    USBOUTPROT = 0x78,    ///< Output Protocol Configuration of the USB Interface
  };

  // ===== UBX configuration key ID components end here =====

  /** Protocol Key ID */
  enum class CfgProto : uint8_t
  {
    UBX = 0x01,
    NMEA = 0x02,
    RTCM3X = 0x04,
    SPARTN = 0x05,
  };

  /** GNSS identifier (UBX gnssId) */
  enum class GnssId : uint8_t
  {
    GPS = 0,
    SBAS = 1,
    GALILEO = 2,
    BEIDOU = 3,
    QZSS = 5,
    GLONASS = 6,
    NAVIC = 7,
  };

  /** GNSS identifier and continuation flag of an RTCM 3 observation message */
  struct RtcmObservationInfo
  {
    GnssId gnss;
    bool more_messages_follow;  ///< Whether more observation messages of the same epoch follow
  };

  // ===== UBX packet components begin here =====

  struct PACKED UbxHeader
  {
    uint8_t sync1;
    uint8_t sync2;
    uint8_t cls;
    uint8_t id;
    uint16_t length;
  };

  struct PACKED CheckSum
  {
    uint8_t CK_A;
    uint8_t CK_B;
  };

  template <typename ValueType>
  struct PACKED CfgData
  {
    uint32_t key;     ///< Configuration Key ID
    ValueType value;  ///< Configuration Value
  };

  template <typename ValueType, size_t N>
  struct PACKED CfgValSet
  {
    const uint8_t version = 0x00;  ///< Message version, set to 0

    /** The layers where the configuration should be applied. */
    enum class CfgLayer : uint8_t
    {
      RAM = 0b001,
      BBR = 0b010,
      FLASH = 0b100,
    } const layers = CfgLayer::RAM;

    const uint8_t reserved1[2] = {};  ///< Reserved

    CfgData<ValueType> data[N];  ///< Configuration data
  };

  // ===== UBX packet components end here =====

  const std::unique_ptr<UbxTransport> transport_;
  UbxScanner scanner_;
  tim::Rate scan_rate_;
  std::optional<Module> module_;
  std::vector<uint8_t> rx_buf_;   ///< Reusable receive buffer for transfers
  std::deque<uint8_t> rx_queue_;  ///< Incoming data retained across transfers and messages

  static constexpr auto kMaxGnssId = std::to_underlying(magic_enum::enum_values<GnssId>().back());
  std::array<bool, kMaxGnssId + 1> gnss_enabled_ = {};  ///< Whether each GNSS is enabled in the receiver

  bool enableMessage(UbxClass _cls, uint8_t _id, bool _enable);

  template <typename T>
  bool cfgValSet(CfgSize _size, CfgGroup _group, uint16_t _id, T _value);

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

  /** Enable or disable a GNSS with the given CFG-SIGNAL-XXX_ENA key and record the state. */
  bool enableGnss(GnssId _gnss, uint16_t _key_id, bool _enable);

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

  /** 5.4 UBX Checksum */
  static CheckSum computeChecksum(const uint8_t* _message, size_t _checksum_pos);

  /** Configuration Key ID | 6.2 Configuration Items */
  static uint32_t configKeyID(CfgSize _size, CfgGroup _group, uint16_t _id);

  /**
   * Parse the GNSS identifier and continuation flag of an RTCM 3 observation message.
   *
   * @param _frame RTCM 3 frame including the preamble, the length and the CRC.
   * @return std::nullopt if `_frame` is not a single RTCM 3 frame or is not an observation message (e.g. 1005).
   */
  static std::optional<RtcmObservationInfo> parseRtcmObservationInfo(const std::vector<uint8_t>& _frame);
};

inline GnssReceiver::UbxClass GnssReceiver::latestClass() const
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

inline GnssReceiver::Module GnssReceiver::getModule() const
{
  return *module_;
}
}  // namespace tobas::ublox

#undef PACKED
