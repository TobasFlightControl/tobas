// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <netinet/in.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "tobas_ntrip_client/rtcm_scanner.hpp"

namespace tobas::ntrip
{
class NtripClient
{
public:
  explicit NtripClient() = default;

  NtripClient(NtripClient&& _other) = delete;
  NtripClient& operator=(NtripClient&& _other) = delete;
  NtripClient(const NtripClient& _other) = delete;
  NtripClient& operator=(const NtripClient& _other) = delete;

  ~NtripClient();

  /**
   * Connect to the NTRIP caster and start receiving data from the mount point.
   * This blocks the calling thread for a while because the communication is blocking.
   */
  bool initialize(
    const char* _server_ip,
    int _server_port,
    const char* _mount_point,
    const char* _user_name,
    const char* _password,
    double _latitude,
    double _longitude);

  /** Receive RTCM 3.x frames from the mount point without blocking. */
  std::vector<std::vector<uint8_t>> receiveRtcmData();

  /** Send an NMEA GGA sentence to the caster. */
  bool sendNmeaGga(const std::string& _gga);

  /** Return whether the client currently has an open socket. */
  inline bool isConnected() const;

private:
  static constexpr size_t kChunkSize = 1024;

  /** Result of requesting a stream from an NTRIP mount point. */
  enum CheckMountPointError
  {
    kNoError,                 ///< The caster accepted the stream request with ICY or HTTP 200 OK.
    kSourceTableReturned,     ///< The caster returned a source table instead of the requested stream.
    kAuthenticationFailure,   ///< The caster rejected the credentials with 401 Unauthorized.
    kRequestSendFailure,      ///< The HTTP stream request could not be sent in full.
    kResponseReceiveFailure,  ///< Receiving the caster's response failed.
    kConnectionClosed,        ///< The caster closed the connection before sending a response.
    kUnexpectedResponse,      ///< The caster returned an unrecognized or unsuccessful response.
  };

  int socket_ = -1;
  sockaddr_in server_addr_ = {};

  char recv_buf_[kChunkSize] = {};  ///< Buffer for received data, parsed after moving to the deque
  std::deque<uint8_t> recv_deque_;  ///< Received data, pushed at the back and popped from the front

  RtcmScanner scanner_;

  /** Close the socket, discard buffered data, and reset the RTCM scanner. */
  void closeSocket();

  /** Send all data to the caster, closing the connection if sending cannot be completed. */
  bool sendData(const std::string& _data);

  /** Request a mount point and classify the NTRIP caster's response. */
  CheckMountPointError
  checkMountPoint(const std::string& _mount_point, const std::string& _user_name, const std::string& _password);
};

inline bool NtripClient::isConnected() const
{
  return socket_ >= 0;
}
}  // namespace tobas::ntrip
