// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ic_drivers/ublox/ubx_payload.hpp"

#include <bit>
#include <cstdint>
#include <cstring>
#include <ios>
#include <ostream>
#include <ranges>
#include <string>

#include <magic_enum/magic_enum.hpp>

#include <tobas_algorithm/binary.hpp>

namespace tobas::ublox::payload
{
namespace
{
template <typename Enum>
std::string toString(Enum _value)
{
  return std::string(magic_enum::enum_name(_value)) + " (" + std::to_string(static_cast<int>(_value)) + ")";
}
}  // namespace

MON_VER::MON_VER(size_t _payload_length) : payload_length_(_payload_length)
{
}

/* ===== Decode Methods ===== */

void ACK_NAK::decode(const uint8_t* _p)
{
  clsID = algo::decodeU8(_p + 0);
  msgID = algo::decodeU8(_p + 1);
}

void ACK_ACK::decode(const uint8_t* _p)
{
  clsID = algo::decodeU8(_p + 0);
  msgID = algo::decodeU8(_p + 1);
}

void MON_VER::decode(const uint8_t* _p)
{
  // MON-VER has a 40-byte fixed part followed by 30-byte extensions.
  constexpr size_t kFixedLength = 40;
  constexpr size_t kExtensionLength = 30;

  // Search the extensions for the module name.
  moduleId.clear();
  for (size_t offset = kFixedLength; offset + kExtensionLength <= payload_length_; offset += kExtensionLength) {
    // Skip extensions that do not start with the module identifier prefix.
    const auto* extension = reinterpret_cast<const char*>(_p + offset);
    constexpr char kModulePrefix[] = "MOD=";
    constexpr auto kModulePrefixLength = sizeof(kModulePrefix) - 1;
    if (std::strncmp(extension, kModulePrefix, kModulePrefixLength) != 0) {
      continue;
    }
    // Read the module name within the current extension.
    const auto* name = extension + kModulePrefixLength;
    constexpr auto kMaxLength = kExtensionLength - kModulePrefixLength;
    const auto length = ::strnlen(name, kMaxLength);
    if (length < kMaxLength) {
      moduleId.assign(name, length);
    }
    return;
  }
}

void NAV_CLOCK::decode(const uint8_t*)
{
  // TODO
}

void NAV_COV::decode(const uint8_t* _p)
{
  iTOW = algo::decodeU32(_p + 0);
  version = algo::decodeU8(_p + 4);
  posCovValid = algo::decodeU8(_p + 5);
  velCovValid = algo::decodeU8(_p + 6);

  posCovNN = std::bit_cast<float>(algo::decodeU32(_p + 16));
  posCovNE = std::bit_cast<float>(algo::decodeU32(_p + 20));
  posCovND = std::bit_cast<float>(algo::decodeU32(_p + 24));
  posCovEE = std::bit_cast<float>(algo::decodeU32(_p + 28));
  posCovED = std::bit_cast<float>(algo::decodeU32(_p + 32));
  posCovDD = std::bit_cast<float>(algo::decodeU32(_p + 36));
  velCovNN = std::bit_cast<float>(algo::decodeU32(_p + 40));
  velCovNE = std::bit_cast<float>(algo::decodeU32(_p + 44));
  velCovND = std::bit_cast<float>(algo::decodeU32(_p + 48));
  velCovEE = std::bit_cast<float>(algo::decodeU32(_p + 52));
  velCovED = std::bit_cast<float>(algo::decodeU32(_p + 56));
  velCovDD = std::bit_cast<float>(algo::decodeU32(_p + 60));
}

void NAV_DOP::decode(const uint8_t*)
{
  // TODO
}

void NAV_EOE::decode(const uint8_t*)
{
  // TODO
}

void NAV_GEOFENCE::decode(const uint8_t*)
{
  // TODO
}

void NAV_HPPOSECEF::decode(const uint8_t*)
{
  // TODO
}

void NAV_HPPOSLLH::decode(const uint8_t* _p)
{
  version = algo::decodeU8(_p + 0);

  const auto flags = algo::decodeU8(_p + 3);
  invalidLlh = (flags >> 0) & 1;

  iTOW = algo::decodeU32(_p + 4);

  lon = algo::decodeI32(_p + 8) * 1e-7;
  lat = algo::decodeI32(_p + 12) * 1e-7;
  height = algo::decodeI32(_p + 16);
  hMSL = algo::decodeI32(_p + 20);

  lonHp = algo::decodeI8(_p + 24) * 1e-9;
  latHp = algo::decodeI8(_p + 25) * 1e-9;
  heightHp = algo::decodeI8(_p + 26) * 0.1;
  hMSLHp = algo::decodeI8(_p + 27) * 0.1;

  hAcc = algo::decodeU32(_p + 28) * 0.1;
  vAcc = algo::decodeU32(_p + 32) * 0.1;
}

void NAV_ODO::decode(const uint8_t*)
{
  // TODO
}

void NAV_ORB::decode(const uint8_t*)
{
  // TODO
}

void NAV_PL::decode(const uint8_t*)
{
  // TODO
}

void NAV_POSECEF::decode(const uint8_t*)
{
  // TODO
}

void NAV_POSLLH::decode(const uint8_t* _p)
{
  iTOW = algo::decodeU32(_p + 0);

  lon = algo::decodeI32(_p + 4) * 1e-7;
  lat = algo::decodeI32(_p + 8) * 1e-7;
  height = algo::decodeI32(_p + 12);
  hMSL = algo::decodeI32(_p + 16);

  hAcc = algo::decodeU32(_p + 20);
  vAcc = algo::decodeU32(_p + 24);
}

void NAV_PVT::decode(const uint8_t* _p)
{
  iTOW = algo::decodeU32(_p + 0);

  year = algo::decodeU16(_p + 4);
  month = algo::decodeU8(_p + 6);
  day = algo::decodeU8(_p + 7);
  hour = algo::decodeU8(_p + 8);
  min = algo::decodeU8(_p + 9);
  sec = algo::decodeU8(_p + 10);

  const auto valid = algo::decodeU8(_p + 11);
  validDate = (valid >> 0) & 1;
  validTime = (valid >> 1) & 1;
  fullyResolved = (valid >> 2) & 1;
  validMag = (valid >> 3) & 1;

  tAcc = algo::decodeU32(_p + 12);
  nano = algo::decodeI32(_p + 16);

  fixType = static_cast<FixType>(algo::decodeU8(_p + 20));

  const auto flags = algo::decodeU8(_p + 21);
  gnssFixOk = (flags >> 0) & 1;
  diffSoln = (flags >> 1) & 1;
  psmState = static_cast<payload::NAV_PVT::PowerSaveModeState>((flags >> 2) & 0x07);
  headVehValid = (flags >> 5) & 1;
  carrSoln = static_cast<payload::NAV_PVT::CarrierPhaseRangeSolution>((flags >> 6) & 0x03);

  const auto flags2 = algo::decodeU8(_p + 22);
  confirmedAvai = (flags2 >> 5) & 1;
  confirmedDate = (flags2 >> 6) & 1;
  confirmedTime = (flags2 >> 7) & 1;

  numSV = algo::decodeU8(_p + 23);

  lon = algo::decodeI32(_p + 24) * 1e-7;
  lat = algo::decodeI32(_p + 28) * 1e-7;
  height = algo::decodeI32(_p + 32);
  hMSL = algo::decodeI32(_p + 36);
  hAcc = algo::decodeU32(_p + 40);
  vAcc = algo::decodeU32(_p + 44);
  velN = algo::decodeI32(_p + 48);
  velE = algo::decodeI32(_p + 52);
  velD = algo::decodeI32(_p + 56);
  gSpeed = algo::decodeI32(_p + 60);
  headMot = algo::decodeI32(_p + 64) * 1e-5;
  sAcc = algo::decodeU32(_p + 68);
  headAcc = algo::decodeU32(_p + 72) * 1e-5;
  pDOP = algo::decodeU16(_p + 76) * 1e-2;

  const auto flags3 = algo::decodeU8(_p + 78);
  invalidLlh = (flags3 >> 0) & 1;

  headVeh = algo::decodeI32(_p + 84) * 1e-5;
  magDec = algo::decodeI16(_p + 88) * 1e-2;
  magAcc = algo::decodeU16(_p + 90) * 1e-2;
}

void NAV_RELPOSNED::decode(const uint8_t*)
{
  // TODO
}

void NAV_RESETODO::decode(const uint8_t*)
{
  // TODO
}

void NAV_SAT::decode(const uint8_t* _p)
{
  iTOW = algo::decodeU32(_p + 0);
  version = algo::decodeU8(_p + 4);
  numSvs = algo::decodeU8(_p + 5);

  satellites.resize(numSvs);

  for (size_t i = 0; i < numSvs; ++i) {
    const auto sv = _p + 8 + i * 12;
    auto& sat = satellites[i];

    sat.gnssId = algo::decodeU8(sv + 0);
    sat.svId = algo::decodeU8(sv + 1);
    sat.cno = algo::decodeU8(sv + 2);
    sat.elev = algo::decodeI8(sv + 3);
    sat.azim = algo::decodeI16(sv + 4);
    sat.prRes = algo::decodeI16(sv + 6) * 0.1;

    const auto flags = algo::decodeU32(sv + 8);
    sat.qualityInd = static_cast<NAV_SAT::Satellite::QualityIndicator>(flags & 0x07);
    sat.svUsed = (flags >> 3) & 1;
    sat.health = static_cast<NAV_SAT::Satellite::Health>((flags >> 4) & 0x03);
    sat.diffCorr = (flags >> 6) & 1;
    sat.smoothed = (flags >> 7) & 1;
    sat.orbitSource = static_cast<NAV_SAT::Satellite::OrbitSource>((flags >> 8) & 0x07);
    sat.ephAvail = (flags >> 11) & 1;
    sat.almAvail = (flags >> 12) & 1;
    sat.anoAvail = (flags >> 13) & 1;
    sat.aopAvail = (flags >> 14) & 1;
    sat.sbasCorrUsed = (flags >> 16) & 1;
    sat.rtcmCorrUsed = (flags >> 17) & 1;
    sat.slasCorrUsed = (flags >> 18) & 1;
    sat.spartnCorrUsed = (flags >> 19) & 1;
    sat.prCorrUsed = (flags >> 20) & 1;
    sat.crCorrUsed = (flags >> 21) & 1;
    sat.doCorrUsed = (flags >> 22) & 1;
    sat.clasCorrUsed = (flags >> 23) & 1;
  }
}

void NAV_SBAS::decode(const uint8_t*)
{
  // TODO
}

void NAV_SIG::decode(const uint8_t*)
{
  // TODO
}

void NAV_SLAS::decode(const uint8_t*)
{
  // TODO
}

void NAV_STATUS::decode(const uint8_t* _p)
{
  iTOW = algo::decodeU32(_p + 0);
  gpsFix = static_cast<FixType>(algo::decodeU8(_p + 4));

  const auto flags = algo::decodeU8(_p + 5);
  gpsFixOk = (flags >> 0) & 1;
  diffSoln = (flags >> 1) & 1;
  wknSet = (flags >> 2) & 1;
  towSet = (flags >> 3) & 1;

  const auto fixStat = algo::decodeU8(_p + 6);
  diffCorr = (fixStat >> 0) & 1;
  mapMatching = static_cast<payload::NAV_STATUS::MapMatchingStatus>((fixStat >> 6) & 0x03);

  const auto flags2 = algo::decodeU8(_p + 7);
  psmState = static_cast<payload::NAV_STATUS::PowerSaveModeState>((flags2 >> 0) & 0x03);
  spoofDetState = static_cast<payload::NAV_STATUS::SpoofDetectionState>((flags2 >> 3) & 0x03);

  ttff = algo::decodeU32(_p + 8);
  msss = algo::decodeU32(_p + 12);
}

void NAV_SVIN::decode(const uint8_t*)
{
  // TODO
}

void NAV_TIMEBDS::decode(const uint8_t*)
{
  // TODO
}

void NAV_TIMEGAL::decode(const uint8_t*)
{
  // TODO
}

void NAV_TIMEGLO::decode(const uint8_t*)
{
  // TODO
}

void NAV_TIMEGPS::decode(const uint8_t* _p)
{
  iTOW = algo::decodeU32(_p + 0);
  fTOW = algo::decodeI32(_p + 4);
  week = algo::decodeI16(_p + 8);
  leapS = algo::decodeI8(_p + 10);

  const auto valid = algo::decodeU8(_p + 11);
  towValid = (valid >> 0) & 1;
  weekValid = (valid >> 1) & 1;
  leapSValid = (valid >> 2) & 1;

  tAcc = algo::decodeU32(_p + 12);
}

void NAV_TIMELS::decode(const uint8_t*)
{
  // TODO
}

void NAV_TIMEQZSS::decode(const uint8_t*)
{
  // TODO
}

void NAV_TIMEUTC::decode(const uint8_t*)
{
  // TODO
}

void NAV_VELECEF::decode(const uint8_t*)
{
  // TODO
}

void NAV_VELNED::decode(const uint8_t* _p)
{
  iTOW = algo::decodeU32(_p + 0);

  velN = algo::decodeI32(_p + 4);
  velE = algo::decodeI32(_p + 8);
  velD = algo::decodeI32(_p + 12);

  speed = algo::decodeU32(_p + 16);
  gSpeed = algo::decodeU32(_p + 20);
  heading = algo::decodeI32(_p + 24) * 1e-5;

  sAcc = algo::decodeU32(_p + 28);
  cAcc = algo::decodeU32(_p + 32) * 1e-5;
}

void RXM_COR::decode(const uint8_t* _p)
{
  version = algo::decodeU8(_p + 0);
  ebno = algo::decodeU8(_p + 1) * 0.125;

  const auto status_info = algo::decodeU32(_p + 4);
  protocol = static_cast<Protocol>((status_info >> 0) & 0x1F);
  errStatus = static_cast<ErrorStatus>((status_info >> 5) & 0x03);
  msgUsed = static_cast<MessageUsed>((status_info >> 7) & 0x03);
  correctionId = (status_info >> 9) & 0xFFFF;
  msgTypeValid = (status_info >> 25) & 1;
  msgSubTypeValid = (status_info >> 26) & 1;
  msgInputHandle = (status_info >> 27) & 1;
  msgEncrypted = static_cast<MessageEncrypted>((status_info >> 28) & 0x03);
  msgDecrypted = static_cast<MessageDecrypted>((status_info >> 30) & 0x03);

  msgType = algo::decodeU16(_p + 8);
  msgSubType = algo::decodeU16(_p + 10);
}

void RXM_MEASX::decode(const uint8_t*)
{
  // TODO
}

void RXM_PMP::decode(const uint8_t*)
{
  // TODO
}

void RXM_PMREQ::decode(const uint8_t*)
{
  // TODO
}

void RXM_QZSSL6::decode(const uint8_t*)
{
  // TODO
}

void RXM_RAWX::decode(const uint8_t*)
{
  // TODO
}

void RXM_RLM::decode(const uint8_t*)
{
  // TODO
}

void RXM_RTCM::decode(const uint8_t* _p)
{
  version = algo::decodeU8(_p + 0);

  const auto flags = algo::decodeU8(_p + 1);
  crcFailed = (flags >> 0) & 1;
  msgUsed = static_cast<MessageUsed>((flags >> 1) & 0x03);

  subType = algo::decodeU16(_p + 2);
  refStation = algo::decodeU16(_p + 4);
  msgType = algo::decodeU16(_p + 6);
}

void RXM_SFRBX::decode(const uint8_t*)
{
  // TODO
}

void RXM_SPARTN::decode(const uint8_t*)
{
  // TODO
}

void RXM_SPARTNKEY::decode(const uint8_t*)
{
  // TODO
}

/* ===== Print Methods ===== */

void ACK_NAK::print(std::ostream& _os) const
{
  _os << "Class ID of the Not-Acknowledged Message: " << static_cast<int>(clsID) << '\n';
  _os << "Message ID of the Not-Acknowledged Message: " << static_cast<int>(msgID) << '\n';
}

void ACK_ACK::print(std::ostream& _os) const
{
  _os << "Class ID of the Acknowledged Message: " << static_cast<int>(clsID) << '\n';
  _os << "Message ID of the Acknowledged Message: " << static_cast<int>(msgID) << '\n';
}

void MON_VER::print(std::ostream& _os) const
{
  _os << "Module identifier: " << moduleId << '\n';
}

void NAV_CLOCK::print(std::ostream&) const
{
  // TODO
}

void NAV_COV::print(std::ostream& _os) const
{
  const auto original_flags = _os.flags();
  _os << std::boolalpha;

  _os << "GPS time of week: " << iTOW << "[ms]\n";
  _os << "Message version (0x00 for this version): " << static_cast<int>(version) << '\n';
  _os << "Position covariance matrix validity flag: " << posCovValid << '\n';
  _os << "Velocity covariance matrix validity flag: " << velCovValid << '\n';

  _os << "Position covariance matrix value p_NN: " << posCovNN << "[m^2]\n";
  _os << "Position covariance matrix value p_NE: " << posCovNE << "[m^2]\n";
  _os << "Position covariance matrix value p_ND: " << posCovND << "[m^2]\n";
  _os << "Position covariance matrix value p_EE: " << posCovEE << "[m^2]\n";
  _os << "Position covariance matrix value p_ED: " << posCovED << "[m^2]\n";
  _os << "Position covariance matrix value p_DD: " << posCovDD << "[m^2]\n";
  _os << "Velocity covariance matrix value v_NN: " << velCovNN << "[m^2/s^2]\n";
  _os << "Velocity covariance matrix value v_NE: " << velCovNE << "[m^2/s^2]\n";
  _os << "Velocity covariance matrix value v_ND: " << velCovND << "[m^2/s^2]\n";
  _os << "Velocity covariance matrix value v_EE: " << velCovEE << "[m^2/s^2]\n";
  _os << "Velocity covariance matrix value v_ED: " << velCovED << "[m^2/s^2]\n";
  _os << "Velocity covariance matrix value v_DD: " << velCovDD << "[m^2/s^2]\n";

  _os.flags(original_flags);
}

void NAV_DOP::print(std::ostream&) const
{
  // TODO
}

void NAV_EOE::print(std::ostream&) const
{
  // TODO
}

void NAV_GEOFENCE::print(std::ostream&) const
{
  // TODO
}

void NAV_HPPOSECEF::print(std::ostream&) const
{
  // TODO
}

void NAV_HPPOSLLH::print(std::ostream& _os) const
{
  const auto original_flags = _os.flags();
  _os << std::boolalpha;

  _os << "Message version (0x00 for this version): " << static_cast<int>(version) << '\n';

  _os << "Invalid lon, lat, height, hMSL, lonHp, latHp, heightHp and hMSLHp: " << invalidLlh << '\n';

  _os << "GPS time of week: " << iTOW << "[ms]\n";

  _os << "Longitude: " << lon << "[deg]\n";
  _os << "Latitude: " << lat << "[deg]\n";
  _os << "Height above ellipsoid: " << height << "[mm]\n";
  _os << "Height above mean sea level: " << hMSL << "[mm]\n";

  _os << "High precision component of longitude: " << lonHp << "[deg]\n";
  _os << "High precision component of latitude: " << latHp << "[deg]\n";
  _os << "High precision component of height above ellipsoid: " << heightHp << "[mm]\n";
  _os << "High precision component of height above mean sea level: " << hMSLHp << "[mm]\n";

  _os << "Horizontal accuracy estimate: " << hAcc << "[mm]\n";
  _os << "Vertical accuracy estimate: " << vAcc << "[mm]\n";

  _os.flags(original_flags);
}

void NAV_ODO::print(std::ostream&) const
{
  // TODO
}

void NAV_ORB::print(std::ostream&) const
{
  // TODO
}

void NAV_PL::print(std::ostream&) const
{
  // TODO
}

void NAV_POSECEF::print(std::ostream&) const
{
  // TODO
}

void NAV_POSLLH::print(std::ostream& _os) const
{
  _os << "GPS time of week: " << iTOW << "[ms]\n";

  _os << "Longitude: " << lon << "[deg]\n";
  _os << "Latitude: " << lat << "[deg]\n";
  _os << "Height above ellipsoid: " << height << "[mm]\n";
  _os << "Height above mean sea level: " << hMSL << "[mm]\n";

  _os << "Horizontal accuracy estimate: " << hAcc << "[mm]\n";
  _os << "Vertical accuracy estimate: " << vAcc << "[mm]\n";
}

void NAV_PVT::print(std::ostream& _os) const
{
  const auto original_flags = _os.flags();
  _os << std::boolalpha;

  _os << "GPS time of week: " << iTOW << "[ms]\n";

  _os << "Year (UTC): " << static_cast<int>(year) << '\n';
  _os << "Month, range 1..12 (UTC): " << static_cast<int>(month) << '\n';
  _os << "Day of month, range 1..31 (UTC): " << static_cast<int>(day) << '\n';
  _os << "Hour of day, range 0..23 (UTC): " << static_cast<int>(hour) << '\n';
  _os << "Minute of hour, range 0..59 (UTC): " << static_cast<int>(min) << '\n';
  _os << "Seconds of minute, range 0..60 (UTC): " << static_cast<int>(sec) << '\n';

  _os << "Valid UTC Date: " << validDate << '\n';
  _os << "Valid UTC time of day: " << validTime << '\n';
  _os << "UTC time of day has been fully resolved: " << fullyResolved << '\n';
  _os << "Valid magnetic declination: " << validMag << '\n';

  _os << "Time accuracy estimate (UTC): " << tAcc << "[ns]\n";
  _os << "Fraction of second, range -1e9 .. 1e9 (UTC): " << nano << "[ns]\n";

  _os << "GNSSfix Type: " << toString(fixType) << '\n';

  _os << "Valid fix (i.e within DOP & accuracy masks): " << gnssFixOk << '\n';
  _os << "Differential corrections were applied: " << diffSoln << '\n';
  _os << "Power Save Mode state: " << toString(psmState) << '\n';
  _os << "Heading of vehicle is valid: " << headVehValid << '\n';
  _os << "Carrier phase range solution status: " << toString(carrSoln) << '\n';

  _os << "Information about UTC Date and Time of Day validity confirmation is available: " << confirmedAvai << '\n';
  _os << "UTC Date validity could be confirmed: " << confirmedDate << '\n';
  _os << "UTC Time of Day could be confirmed: " << confirmedTime << '\n';

  _os << "Number of satellites used in Nav Solution: " << static_cast<int>(numSV) << '\n';

  _os << "Longitude: " << lon << "[deg]\n";
  _os << "Latitude: " << lat << "[deg]\n";
  _os << "Height above ellipsoid: " << height << "[mm]\n";
  _os << "Height above mean sea level: " << hMSL << "[mm]\n";
  _os << "Horizontal accuracy estimate: " << hAcc << "[mm]\n";
  _os << "Vertical accuracy estimate: " << vAcc << "[mm]\n";
  _os << "NED north velocity: " << velN << "[m/s]\n";
  _os << "NED east velocity: " << velE << "[m/s]\n";
  _os << "NED down velocity: " << velD << "[m/s]\n";
  _os << "Ground Speed (2-D): " << gSpeed << "[mm/s]\n";
  _os << "Heading of motion (2-D): " << headMot << "[deg]\n";
  _os << "Speed accuracy estimate: " << sAcc << "[mm/s]\n";
  _os << "Heading accuracy estimate: " << headAcc << "[deg]\n";
  _os << "Position DOP: " << pDOP << '\n';

  _os << "Invalid lon, lat, height and hMSL: " << invalidLlh << '\n';

  _os << "Heading of vehicle (2-D): " << headVeh << "[deg]\n";
  _os << "Magnetic declination: " << magDec << "[deg]\n";
  _os << "Magnetic declination accuracy: " << magAcc << "[deg]\n";

  _os.flags(original_flags);
}

void NAV_RELPOSNED::print(std::ostream&) const
{
  // TODO
}

void NAV_RESETODO::print(std::ostream&) const
{
  // TODO
}

void NAV_SAT::print(std::ostream& _os) const
{
  const auto original_flags = _os.flags();
  _os << std::boolalpha;

  _os << "GPS time of week: " << iTOW << "[ms]\n";
  _os << "Message version: " << static_cast<int>(version) << '\n';
  _os << "Number of satellites: " << static_cast<int>(numSvs) << '\n';

  for (const auto& [i, sat] : std::views::enumerate(satellites)) {
    _os << "Satellite[" << i << "] " << "gnssId=" << static_cast<int>(sat.gnssId) << ", "
        << "svId=" << static_cast<int>(sat.svId) << ", "
        << "cno=" << static_cast<int>(sat.cno) << "[dB-Hz], " << "elev=" << static_cast<int>(sat.elev) << "[deg], "
        << "azim=" << sat.azim << "[deg], " << "prRes=" << sat.prRes << "[m], "
        << "qualityInd=" << toString(sat.qualityInd) << ", "
        << "svUsed=" << sat.svUsed << ", "
        << "health=" << toString(sat.health) << ", "
        << "diffCorr=" << sat.diffCorr << ", " << "smoothed=" << sat.smoothed << ", "
        << "orbitSource=" << toString(sat.orbitSource) << ", "
        << "ephAvail=" << sat.ephAvail << ", " << "almAvail=" << sat.almAvail << ", "
        << "anoAvail=" << sat.anoAvail << ", " << "aopAvail=" << sat.aopAvail << ", "
        << "sbasCorrUsed=" << sat.sbasCorrUsed << ", "
        << "rtcmCorrUsed=" << sat.rtcmCorrUsed << ", " << "slasCorrUsed=" << sat.slasCorrUsed << ", "
        << "spartnCorrUsed=" << sat.spartnCorrUsed << ", " << "prCorrUsed=" << sat.prCorrUsed << ", "
        << "crCorrUsed=" << sat.crCorrUsed << ", " << "doCorrUsed=" << sat.doCorrUsed << ", "
        << "clasCorrUsed=" << sat.clasCorrUsed << '\n';
  }

  _os.flags(original_flags);
}

void NAV_SBAS::print(std::ostream&) const
{
  // TODO
}

void NAV_SIG::print(std::ostream&) const
{
  // TODO
}

void NAV_SLAS::print(std::ostream&) const
{
  // TODO
}

void NAV_STATUS::print(std::ostream& _os) const
{
  const auto original_flags = _os.flags();
  _os << std::boolalpha;

  _os << "GPS time of week: " << iTOW << "[ms]\n";
  _os << "GPSfix Type: " << toString(gpsFix) << '\n';

  _os << "Position and velocity valid and within DOP and ACC Masks: " << gpsFixOk << '\n';
  _os << "Differential corrections were applied: " << diffSoln << '\n';
  _os << "Week Number valid: " << wknSet << '\n';
  _os << "Time of Week valid: " << towSet << '\n';

  _os << "Differential corrections available: " << diffCorr << '\n';
  _os << "Map matching status: " << toString(mapMatching) << '\n';

  _os << "Power save mode state: " << toString(psmState) << '\n';
  _os << "Spoofing detection state: " << toString(spoofDetState) << '\n';

  _os << "Time to first fix: " << ttff << "[ms]\n";
  _os << "Milliseconds since Startup / Reset: " << msss << "[ms]\n";

  _os.flags(original_flags);
}

void NAV_SVIN::print(std::ostream&) const
{
  // TODO
}

void NAV_TIMEBDS::print(std::ostream&) const
{
  // TODO
}

void NAV_TIMEGAL::print(std::ostream&) const
{
  // TODO
}

void NAV_TIMEGLO::print(std::ostream&) const
{
  // TODO
}

void NAV_TIMEGPS::print(std::ostream& _os) const
{
  const auto original_flags = _os.flags();
  _os << std::boolalpha;

  _os << "GPS time of week of the navigation epoch: " << iTOW << "[ms]\n";
  _os << "Fractional part of iTOW: " << fTOW << "[ns]\n";
  _os << "GPS week number of the navigation epoch: " << week << '\n';
  _os << "GPS leap seconds (GPS-UTC): " << static_cast<int>(leapS) << "[s]\n";

  _os << "Valid GPS time of week: " << towValid << '\n';
  _os << "Valid GPS week number: " << weekValid << '\n';
  _os << "Valid GPS leap seconds: " << leapSValid << '\n';

  _os << "Time Accuracy Estimate: " << tAcc << "[ns]\n";

  _os.flags(original_flags);
}

void NAV_TIMELS::print(std::ostream&) const
{
  // TODO
}

void NAV_TIMEQZSS::print(std::ostream&) const
{
  // TODO
}

void NAV_TIMEUTC::print(std::ostream&) const
{
  // TODO
}

void NAV_VELECEF::print(std::ostream&) const
{
  // TODO
}

void NAV_VELNED::print(std::ostream& _os) const
{
  _os << "GPS time of week: " << iTOW << "[ms]\n";

  _os << "North velocity component: " << velN << "[cm/s]\n";
  _os << "East velocity component: " << velE << "[cm/s]\n";
  _os << "Down velocity component: " << velD << "[cm/s]\n";

  _os << "Speed (3-D): " << speed << "[cm/s]\n";
  _os << "Ground Speed (3-D): " << gSpeed << "[cm/s]\n";
  _os << "Heading of motion 2-D: " << heading << "[deg]\n";

  _os << "Speed accuracy estimate: " << sAcc << "[mm/s]\n";
  _os << "Course / Heading accuracy estimate: " << cAcc << "[deg]\n";
}

void RXM_COR::print(std::ostream& _os) const
{
  const auto original_flags = _os.flags();
  _os << std::boolalpha;

  _os << "Message version: " << static_cast<int>(version) << '\n';
  _os << "Energy per bit to noise power spectral density ratio (Eb/N0): " << ebno << "[dB]";
  if (ebno == 0.0) {
    _os << " (unknown)";
  }
  _os << '\n';

  _os << "Correction protocol: " << toString(protocol) << '\n';
  _os << "Correction error status: " << toString(errStatus) << '\n';
  _os << "Message usage: " << toString(msgUsed) << '\n';
  _os << "Correction stream identifier: " << correctionId << '\n';
  _os << "Message type valid: " << msgTypeValid << '\n';
  _os << "Message subtype valid: " << msgSubTypeValid << '\n';
  _os << "Input handling supported: " << msgInputHandle << '\n';
  _os << "Encryption status: " << toString(msgEncrypted) << '\n';
  _os << "Decryption status: " << toString(msgDecrypted) << '\n';

  _os << "Message type: " << msgType << '\n';
  _os << "Message subtype: " << msgSubType << '\n';

  _os.flags(original_flags);
}

void RXM_MEASX::print(std::ostream&) const
{
  // TODO
}

void RXM_PMP::print(std::ostream&) const
{
  // TODO
}

void RXM_PMREQ::print(std::ostream&) const
{
  // TODO
}

void RXM_QZSSL6::print(std::ostream&) const
{
  // TODO
}

void RXM_RAWX::print(std::ostream&) const
{
  // TODO
}

void RXM_RLM::print(std::ostream&) const
{
  // TODO
}

void RXM_RTCM::print(std::ostream& _os) const
{
  const auto original_flags = _os.flags();
  _os << std::boolalpha;

  _os << "Message version: " << static_cast<int>(version) << '\n';

  _os << "RTCM CRC failed: " << crcFailed << '\n';
  _os << "Message usage: " << toString(msgUsed) << '\n';

  _os << "RTCM message subtype: " << subType << '\n';
  _os << "Reference station ID: " << refStation << '\n';
  _os << "RTCM message type: " << msgType << '\n';

  _os.flags(original_flags);
}

void RXM_SFRBX::print(std::ostream&) const
{
  // TODO
}

void RXM_SPARTN::print(std::ostream&) const
{
  // TODO
}

void RXM_SPARTNKEY::print(std::ostream&) const
{
  // TODO
}
}  // namespace tobas::ublox::payload
