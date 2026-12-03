// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <cstddef>
#include <cstdint>

#define PACKED __attribute__((__packed__))  // Struct member variables are contiguous in memory.

namespace tobas::ublox
{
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

/** Protocol Key ID */
enum class CfgProto : uint8_t
{
  UBX = 0x01,
  NMEA = 0x02,
  RTCM3X = 0x04,
  SPARTN = 0x05,
};

namespace cfg_key
{
/** Configuration size identifiers in bits 30:28 of a configuration key ID. */
enum class Size : uint8_t
{
  ONE_BIT = 0x01,  ///< Only the LSB is used.
  ONE_BYTE = 0x02,
  TWO_BYTES = 0x03,
  FOUR_BYTES = 0x04,
  EIGHT_BYTES = 0x05,
};

/** Configuration group identifiers in bits 23:16 of a configuration key ID. */
enum class Group : uint8_t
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
}  // namespace cfg_key

namespace packet
{
struct PACKED Header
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
struct PACKED CfgValGet
{
  const uint8_t version = 0x01;  ///< Message version (0x01 for this version)

  /** The layer from which the configuration item was retrieved */
  enum Layer : uint8_t
  {
    RAM = 0,
    BBR = 1,
    FLASH = 2,
    DEFAULT = 7,
  } const layer = RAM;

  uint16_t position = 0;  ///< Number of configuration items skipped in the result set before constructing this message

  CfgData<ValueType> data[N];  ///< Configuration data (key and value pairs)
};

template <typename ValueType, size_t N>
struct PACKED CfgValSet
{
  const uint8_t version = 0x00;  ///< Message version (0x00 for this version)

  /** The layers where the configuration should be applied */
  enum Layer : uint8_t
  {
    RAM = 0b001,
    BBR = 0b010,
    FLASH = 0b100,
  } const layers = RAM;

  const uint8_t reserved1[2]{};  ///< Reserved

  CfgData<ValueType> data[N];  ///< Configuration data (key and value pairs)
};
}  // namespace packet
}  // namespace tobas::ublox

#undef PACKED
