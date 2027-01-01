// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <cstddef>
#include <cstdint>
#include <iostream>
#include <string>
#include <vector>

namespace tobas::ublox::payload
{
/** GNSSfix Type */
enum class FixType : uint8_t
{
  NO_FIX = 0,
  DEAD_RECKONING_ONLY = 1,
  FIX_2D = 2,
  FIX_3D = 3,
  GPS_DEAD_RECKONING_COMBINED = 4,
  TIME_ONLY_FIX = 5,
};

struct Payload
{
  virtual void decode(const uint8_t* _p) = 0;
  virtual void print(std::ostream& _os) const = 0;

  friend std::ostream& operator<<(std::ostream& _os, const Payload& _arg)
  {
    _arg.print(_os);
    return _os;
  }
};

struct ACK_NAK : public Payload
{
  uint8_t clsID;  ///< Class ID of the Not-Acknowledged Message
  uint8_t msgID;  ///< Message ID of the Not-Acknowledged Message

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct ACK_ACK : public Payload
{
  uint8_t clsID;  ///< Class ID of the Acknowledged Message
  uint8_t msgID;  ///< Message ID of the Acknowledged Message

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct MON_VER : public Payload
{
  explicit MON_VER(size_t _payload_length);

  std::string moduleId;  ///< Module identifier

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;

private:
  const size_t payload_length_;
};

struct NAV_CLOCK : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_COV : public Payload
{
  uint32_t iTOW;     ///< GPS time of week [ms]
  uint8_t version;   ///< Message version (0x00 for this version)
  bool posCovValid;  ///< Position covariance matrix validity flag
  bool velCovValid;  ///< Velocity covariance matrix validity flag

  float posCovNN;  ///< Position covariance matrix value p_NN [m^2]
  float posCovNE;  ///< Position covariance matrix value p_NE [m^2]
  float posCovND;  ///< Position covariance matrix value p_ND [m^2]
  float posCovEE;  ///< Position covariance matrix value p_EE [m^2]
  float posCovED;  ///< Position covariance matrix value p_ED [m^2]
  float posCovDD;  ///< Position covariance matrix value p_DD [m^2]
  float velCovNN;  ///< Velocity covariance matrix value v_NN [m^2/s^2]
  float velCovNE;  ///< Velocity covariance matrix value v_NE [m^2/s^2]
  float velCovND;  ///< Velocity covariance matrix value v_ND [m^2/s^2]
  float velCovEE;  ///< Velocity covariance matrix value v_EE [m^2/s^2]
  float velCovED;  ///< Velocity covariance matrix value v_ED [m^2/s^2]
  float velCovDD;  ///< Velocity covariance matrix value v_DD [m^2/s^2]

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_DOP : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_EOE : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_GEOFENCE : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_HPPOSECEF : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_HPPOSLLH : public Payload
{
  uint8_t version;  ///< Message version (0x00 for this version)

  // flags: Additional flags
  bool invalidLlh;  ///< Invalid lon, lat, height, hMSL, lonHp, latHp, heightHp and hMSLHp

  uint32_t iTOW;  ///< GPS time of week [ms]

  double lon;      ///< Longitude [deg]
  double lat;      ///< Latitude [deg]
  int32_t height;  ///< Height above ellipsoid [mm]
  int32_t hMSL;    ///< Height above mean sea level [mm]

  double lonHp;     ///< High precision component of longitude [deg]
  double latHp;     ///< High precision component of latitude [deg]
  double heightHp;  ///< High precision component of height above ellipsoid [mm]
  double hMSLHp;    ///< High precision component of height above mean sea level [mm]

  uint32_t hAcc;  ///< Horizontal accuracy estimate [mm]
  uint32_t vAcc;  ///< Vertical accuracy estimate [mm]

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_ODO : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_ORB : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_PL : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_POSECEF : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_POSLLH : public Payload
{
  uint32_t iTOW;  ///< GPS time of week [ms]

  double lon;      ///< Longitude [deg]
  double lat;      ///< Latitude [deg]
  int32_t height;  ///< Height above ellipsoid [mm]
  int32_t hMSL;    ///< Height above mean sea level [mm]

  uint32_t hAcc;  ///< Horizontal accuracy estimate [mm]
  uint32_t vAcc;  ///< Vertical accuracy estimate [mm]

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_PVT : public Payload
{
  uint32_t iTOW;  ///< GPS time of week [ms]

  uint16_t year;  ///< Year (UTC) [y]
  uint8_t month;  ///< Month, range 1..12 (UTC) [month]
  uint8_t day;    ///< Day of month, range 1..31 (UTC) [d]
  uint8_t hour;   ///< Hour of day, range 0..23 (UTC) [h]
  uint8_t min;    ///< Minute of hour, range 0..59 (UTC) [min]
  uint8_t sec;    ///< Seconds of minute, range 0..60 (UTC) [s]

  // valid: Validity flags
  bool validDate;      ///< Valid UTC Date
  bool validTime;      ///< Valid UTC Time of Day
  bool fullyResolved;  ///< UTC Time of Day has been fully resolved
  bool validMag;       ///< Valid Magnetic declination

  uint32_t tAcc;  ///< Time accuracy estimate (UTC) [ns]
  int32_t nano;   ///< Fraction of second, range -1e9 .. 1e9 (UTC) [ns]

  FixType fixType;  ///< GNSSfix Type

  // flags: Fix status flags
  bool gnssFixOk;  ///< Valid fix (i.e within DOP & accuracy masks)
  bool diffSoln;   ///< Differential corrections were applied
  /** Power Save Mode state */
  enum class PowerSaveModeState : uint8_t
  {
    NOT_ACTIVE = 0,
    ENABLED = 1,
    ACQUISITION = 2,
    TRACKING = 3,
    POWER_OPTIMIXED_TRACKING = 4,
    INACTIVE = 5,
  } psmState;
  bool headVehValid;  ///< Heading of vehicle is valid
  /** Carrier phase range solution status */
  enum class CarrierPhaseRangeSolution : uint8_t
  {
    NONE = 0,      ///< No carrier phase range solution
    FLOATING = 1,  ///< Carrier phase range solution with floating ambiguities
    FIXED = 2,     ///< Carrier phase range solution with fixed ambiguities
  } carrSoln;

  // flags2: Additional flags
  bool confirmedAvai;  ///< Information about UTC Date and Time of Day validity confirmation is available
  bool confirmedDate;  ///< UTC Date validity could be confirmed
  bool confirmedTime;  ///< UTC Time of Day could be confirmed

  uint8_t numSV;  ///< Number of satellites used in Nav Solution

  double lon;      ///< Longitude [deg]
  double lat;      ///< Latitude [deg]
  int32_t height;  ///< Height above ellipsoid [mm]
  int32_t hMSL;    ///< Height above mean sea level [mm]
  uint32_t hAcc;   ///< Horizontal accuracy estimate [mm]
  uint32_t vAcc;   ///< Vertical accuracy estimate [mm]
  int32_t velN;    ///< NED north veloity [mm/s]
  int32_t velE;    ///< NED east veloity [mm/s]
  int32_t velD;    ///< NED down veloity [mm/s]
  int32_t gSpeed;  ///< Ground Speed (2-D) [mm/s]
  double headMot;  ///< Heading of motion (2-D) [deg]
  uint32_t sAcc;   ///< Speed accuracy estimate [mm/s]
  double headAcc;  ///< Heading accuracy estimate [deg]
  double pDOP;     ///< Position DOP

  // flags3: Additional flags
  bool invalidLlh;  ///< Invalid lon, lat, height and hMSL

  double headVeh;  ///< Heading of vehicle (2-D) [deg]
  double magDec;   ///< Magnetic declination [deg]
  double magAcc;   ///< Magnetic declination accuracy [deg]

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_RELPOSNED : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_RESETODO : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_SAT : public Payload
{
  struct Satellite
  {
    uint8_t gnssId;  ///< GNSS identifier for assignment
    uint8_t svId;    ///< Satellite identifier for assignment
    uint8_t cno;     ///< Carrier to noise ratio [dB-Hz]
    int8_t elev;     ///< Elevation [deg]
    int16_t azim;    ///< Azimuth [deg]
    double prRes;    ///< Pseudorange residual [m]
    enum class QualityIndicator : uint8_t
    {
      NO_SIGNAL = 0,
      SEARCHING_SIGNAL = 1,
      SIGNAL_ACQUIRED = 2,
      SIGNAL_DETECTED_BUT_UNUSABLE = 3,
      CODE_LOCKED_AND_TIME_SYNCHRONIZED = 4,
      CODE_AND_CARRIER_LOCKED_AND_TIME_SYNCHRONIZED = 5,
    } qualityInd;  ///< Signal quality indicator
    bool svUsed;   ///< Signal in the subset specified in Signal Identifiers is currently being used for navigation
    enum class Health : uint8_t
    {
      UNKNOWN = 0,
      HEALTHY = 1,
      UNHEALTHY = 2,
    } health;       ///< Signal health flag
    bool diffCorr;  ///< Differential correction data is available for this SV
    bool smoothed;  ///< Carrier smoothed pseudorange used
    enum class OrbitSource : uint8_t
    {
      NO_ORBIT_INFORMATION_AVAILABLE = 0,
      EPHEMERIS_USED = 1,
      ALMANAC_USED = 2,
      ASSIST_NOW_OFFLINE_ORBIT_USED = 3,
      ASSIST_NOW_AUTONOMOUS_ORBIT_USED = 4,
      OTHER_ORBIT_INFORMATION_USED = 5,
    } orbitSource;        ///< Orbit source
    bool ephAvail;        ///< Ephemeris is available for this SV
    bool almAvail;        ///< almanac is available for this SV
    bool anoAvail;        ///< AssistNow Offline data is available for this SV
    bool aopAvail;        ///< AssistNow Autonomous data is available for this SV
    bool sbasCorrUsed;    ///< SBAS corrections have been used
    bool rtcmCorrUsed;    ///< RTCM corrections have been used
    bool slasCorrUsed;    ///< QZSS SLAS corrections have been used
    bool spartnCorrUsed;  ///< SPARTN corrections have been used
    bool prCorrUsed;      ///< Pseudorange corrections have been used
    bool crCorrUsed;      ///< Carrier range corrections have been used
    bool doCorrUsed;      ///< Range rate (Doppler) corrections have been used
    bool clasCorrUsed;    ///< CLAS corrections have been used
  };

  uint32_t iTOW;    ///< GPS time of week [ms]
  uint8_t version;  ///< Message version
  uint8_t numSvs;   ///< Number of satellites

  std::vector<Satellite> satellites;

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_SBAS : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_SIG : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_SLAS : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_STATUS : public Payload
{
  uint32_t iTOW;   ///< GPS time of week [ms]
  FixType gpsFix;  ///< GPSfix Type, this value does not qualify a fix as valid and within the limits

  // flags: Navigation Status Flags
  bool gpsFixOk;  ///< Position and velocity valid and within DOP and ACC Masks
  bool diffSoln;  ///< Differential corrections were applied
  bool wknSet;    ///< Week Number valid
  bool towSet;    ///< Time of Week valid

  // fixStat: Fix Status Information
  bool diffCorr;  ///< Differential corrections available
  /** Map matching status */
  enum class MapMatchingStatus : uint8_t
  {
    NONE = 0b00,
    VALID_BUT_NOT_USED = 0b01,  ///< Valid but not used, i.e. map matching data was received, but was too old
    VALID_AND_USED_1 = 0b10,    ///< Valid and used, map matching data was applied
    /**
     * Valid and used, map matching data was applied.
     * In case of sensor unavailability map matching data enables dead reckoning.
     * This requires map matched latitude/longitude or heading data.
     */
    VALID_AND_USED_2 = 0b11,
  } mapMatching;

  // flags2: Further information about navigation output
  /** Power save mode state */
  enum class PowerSaveModeState : uint8_t
  {
    ACQUISITION = 0,
    TRACKING = 1,
    POWER_OPTIMIXED_TRACKING = 2,
    INACTIVE = 3,
  } psmState;
  /** Spoofing detection state */
  enum class SpoofDetectionState : uint8_t
  {
    UNKNOWN_OR_DEACTIVATED = 0,
    NO_SPOOFING_INDICATED = 1,
    SPOOFING_INDICATED = 2,
    MULTIPLE_SPOOFING_INDICATIONS = 3,
  } spoofDetState;

  uint32_t ttff;  ///< Time to first fix [ms]
  uint32_t msss;  ///< Milliseconds since Startup / Reset [ms]

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_SVIN : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_TIMEBDS : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_TIMEGAL : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_TIMEGLO : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_TIMEGPS : public Payload
{
  uint32_t iTOW;  ///< GPS time of week of the navigation epoch [ms]
  int32_t fTOW;   ///< Fractional part of iTOW [ns]
  int16_t week;   ///< GPS week number of the navigation epoch
  int8_t leapS;   ///< GPS leap seconds (GPS-UTC) [s]

  // valid: Validity Flags
  bool towValid;    ///< Valid GPS time of week
  bool weekValid;   ///< Valid GPS week number
  bool leapSValid;  ///< Valid GPS leap seconds

  uint32_t tAcc;  ///< Time Accuracy Estimate [ns]

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_TIMELS : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_TIMEQZSS : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_TIMEUTC : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_VELECEF : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct NAV_VELNED : public Payload
{
  uint32_t iTOW;  ///< GPS time of week [ms]

  int32_t velN;  ///< North velocity component [cm/s]
  int32_t velE;  ///< East velocity component [cm/s]
  int32_t velD;  ///< Down velocity component [cm/s]

  uint32_t speed;   ///< Speed (3-D) [cm/s]
  uint32_t gSpeed;  ///< Ground Speed (2-D) [cm/s]
  double heading;   ///< Heading of motion 2-D [deg]

  uint32_t sAcc;  ///< Speed accuracy estimate [cm/s]
  double cAcc;    ///< Course / Heading accuracy estimate [deg]

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

/** Differential correction input status. */
struct RXM_COR : public Payload
{
  uint8_t version;  ///< Message version (0x01 for this version)
  double ebno;      ///< Energy per bit to noise power spectral density ratio (Eb/N0), 0: unknown

  // statusInfo: Message input status information
  /** Input correction data protocol */
  enum class Protocol : uint8_t
  {
    UNKNOWN = 0,
    RTCM3 = 1,
    SPARTN = 2,
    UBX_RXM_PMP = 29,
    UBX_RXM_QZSSL6 = 30,
  } protocol;
  /** Error status of the received correction message content based on possibly available error codes or checksums */
  enum class ErrorStatus : uint8_t
  {
    UNKNOWN = 0,
    ERROR_FREE = 1,
    ERRONEOUS = 2,
  } errStatus;
  /** Status of receiver using the input message */
  enum class MessageUsed : uint8_t
  {
    UNKNOWN = 0,
    NOT_USED = 1,
    USED = 2,
  } msgUsed;
  uint16_t correctionId;  ///< Identifier for the correction stream
  bool msgTypeValid;      ///< Validity of the msgType field
  bool msgSubTypeValid;   ///< Validity of the msgSubType field
  bool msgInputHandle;    ///< Input handling support of the input message
  /** Encryption status of the input message */
  enum class MessageEncrypted : uint8_t
  {
    UNKNOWN = 0,
    NOT_ENCRYPTED = 1,
    ENCRYPTED = 2,
  } msgEncrypted;
  /** Decryption status of the input message */
  enum class MessageDecrypted : uint8_t
  {
    UNKNOWN = 0,
    NOT_DECRYPTED = 1,
    DECRYPTED = 2,
  } msgDecrypted;

  uint16_t msgType;     ///< Message type
  uint16_t msgSubType;  ///< Message subtype

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_MEASX : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_PMP : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_PMREQ : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_QZSSL6 : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_RAWX : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_RLM : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

/** RTCM input status. */
struct RXM_RTCM : public Payload
{
  uint8_t version;  ///< Message version (0x02 for this version)

  // flags: RTCM input status flags
  bool crcFailed;  ///< 0 when RTCM message received and passed CRC check, 1 when failed
  enum class MessageUsed : uint8_t
  {
    DO_NOT_KNOW = 0,
    NOT_USED = 1,
    USED = 2,
  } msgUsed;

  uint16_t subType;     ///< Message subtype, only applicable to u-blox proprietary RTCM message 4072
  uint16_t refStation;  ///< Reference station ID, or 0xFFFF when unavailable
  uint16_t msgType;     ///< Message type

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_SFRBX : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_SPARTN : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};

struct RXM_SPARTNKEY : public Payload
{
  // TODO

  void decode(const uint8_t* _p) override;
  void print(std::ostream& _os) const override;
};
}  // namespace tobas::ublox::payload
