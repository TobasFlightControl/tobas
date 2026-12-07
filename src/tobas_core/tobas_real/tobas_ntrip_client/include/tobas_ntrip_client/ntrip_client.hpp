// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <expected>
#include <functional>
#include <stop_token>
#include <string>
#include <thread>
#include <vector>

#include "tobas_ntrip_client/rtcm_scanner.hpp"

namespace tobas::ntrip
{
class NtripClient
{
public:
  /** Connection lifecycle shared by the calling and initialization threads. */
  enum class Status
  {
    kDisconnected,
    kInitializing,
    kConnected,
  };

  explicit NtripClient() = default;

  NtripClient(NtripClient&& _other) = delete;
  NtripClient& operator=(NtripClient&& _other) = delete;
  NtripClient(const NtripClient& _other) = delete;
  NtripClient& operator=(const NtripClient& _other) = delete;

  ~NtripClient();

  /** Cancel initialization and close the connection from the calling thread. */
  void disconnect();

  /** Initialize asynchronously within the timeout and report the result or error through the callback. */
  void initialize(
    const std::string& _server_ip,
    uint16_t _server_port,
    const std::string& _mount_point,
    const std::string& _user_name,
    const std::string& _password,
    double _latitude,
    double _longitude,
    std::chrono::milliseconds _timeout,
    const std::function<void(const std::expected<void, std::string>&)>& _callback);

  /**
   * Receive the oldest valid RTCM frame without blocking, retaining later bytes for subsequent calls.
   * Return an empty vector if no complete frame is available, or an error if disconnected or reception fails.
   */
  std::expected<std::vector<uint8_t>, std::string> receiveRtcmData();

  /** Send an NMEA GGA sentence to the caster. */
  std::expected<void, std::string> sendNmeaGga(const std::string& _gga);

  /** Return the current connection status. */
  inline Status status() const;

private:
  static constexpr size_t kChunkSize = 1024;

  int socket_ = -1;
  std::atomic<Status> status_ = Status::kDisconnected;
  char recv_buf_[kChunkSize];       ///< Buffer for received data, parsed after moving to the deque
  std::deque<uint8_t> recv_deque_;  ///< Received data, pushed at the back and popped from the front
  RtcmScanner scanner_;
  std::jthread initialize_thread_;

  /** Perform initialization using a shared deadline, returning an error description on failure. */
  std::expected<void, std::string> initializeImpl(
    const std::string& _server_ip,
    uint16_t _server_port,
    const std::string& _mount_point,
    const std::string& _user_name,
    const std::string& _password,
    double _latitude,
    double _longitude,
    std::chrono::steady_clock::time_point _deadline,
    std::stop_token _stop);

  /** Close the socket, discard buffered data, and reset the RTCM scanner. */
  void closeSocket();

  /** Send all data to the caster, closing the connection if sending cannot be completed. */
  std::expected<void, std::string> sendData(const std::string& _data);
};

inline NtripClient::Status NtripClient::status() const
{
  return status_.load();
}
}  // namespace tobas::ntrip
