// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ntrip_client/ntrip_client.hpp"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <sys/select.h>
#include <unistd.h>

#include <cerrno>
#include <format>
#include <iostream>

#include <boost/beast/core/detail/base64.hpp>

#include "tobas_ntrip_client/source_table_reader.hpp"

namespace tobas::ntrip
{
namespace
{
/** Enable non-blocking mode and return the original socket flags, or -1 on failure. */
int enableNonblockingMode(int _fd)
{
  const auto flags = ::fcntl(_fd, F_GETFL);
  if (flags == -1) {
    std::cerr << "Failed to read the NTRIP socket flags.\n";
    return -1;
  }
  if (::fcntl(_fd, F_SETFL, flags | O_NONBLOCK) == -1) {
    std::cerr << "Failed to enable non-blocking mode for the NTRIP socket.\n";
    return -1;
  }

  return flags;
}

/** Restore the original socket flags after a temporary switch to non-blocking mode. */
bool restoreSocketFlags(int _fd, int _flags)
{
  if (::fcntl(_fd, F_SETFL, _flags) == -1) {
    std::cerr << "Failed to restore the original NTRIP socket flags.\n";
    return false;
  }

  return true;
}

/** Connect over TCP with a timeout. */
bool connectWithTimeout(int _fd, const sockaddr* _addr, socklen_t _len, timeval& _timeout)
{
  // Switch to non-blocking before connecting.
  const auto flags = enableNonblockingMode(_fd);
  if (flags < 0) {
    return false;
  }

  // `EINPROGRESS` means the handshake has started, so wait for it with `select()` below.
  if (::connect(_fd, _addr, _len) == -1 && errno != EINPROGRESS) {
    std::cerr << "Failed to start the TCP connection to the NTRIP caster.\n";
    restoreSocketFlags(_fd, flags);
    return false;
  }

  // Restore the blocking mode.
  if (!restoreSocketFlags(_fd, flags)) {
    return false;
  }

  // Wait for the socket to become ready.
  fd_set read_fd;
  fd_set write_fd;
  fd_set err_fd;
  FD_ZERO(&read_fd);
  FD_ZERO(&write_fd);
  FD_ZERO(&err_fd);
  FD_SET(_fd, &read_fd);
  FD_SET(_fd, &write_fd);
  FD_SET(_fd, &err_fd);
  const int sock_num = ::select(_fd + 1, &read_fd, &write_fd, &err_fd, &_timeout);
  if (sock_num < 0) {
    std::cerr << "Failed to wait for the NTRIP TCP connection to complete.\n";
    return false;
  }
  if (sock_num == 0) {
    std::cerr << "Timed out waiting for the TCP connection to the NTRIP caster to complete.\n";
    return false;
  }
  if (!FD_ISSET(_fd, &read_fd) && !FD_ISSET(_fd, &write_fd)) {
    std::cerr << "NTRIP TCP connection did not become ready for reading or writing.\n";
    return false;
  }

  // Make sure that `SO_ERROR` is clear.
  int optval = 0;
  auto optlen = static_cast<socklen_t>(sizeof(optval));
  if (::getsockopt(_fd, SOL_SOCKET, SO_ERROR, &optval, &optlen) < 0) {
    std::cerr << "Failed to read the NTRIP TCP connection status (SO_ERROR).\n";
    return false;
  }
  if (optval != 0) {
    std::cerr << "TCP connection to the NTRIP caster failed.\n";
    return false;
  }

  return true;
}

/** Receive without blocking. Return the received size, or -1 on error or when no data was available. */
ssize_t nonblockReceive(int _fd, void* _buf, size_t _n, int _flags)
{
  // Save the original socket flags and temporarily enable non-blocking mode.
  const auto flags = enableNonblockingMode(_fd);
  if (flags < 0) {
    return -1;
  }

  // Receive available data without waiting for more data to arrive.
  const auto result = ::recv(_fd, _buf, _n, _flags);

  // Restore the original socket flags so subsequent operations use the previous mode.
  if (!restoreSocketFlags(_fd, flags)) {
    return -1;
  }

  return result;
}

/** Encode the input string as Base64 for HTTP Basic authentication. */
std::string base64Encode(const std::string& _src)
{
  std::string dst;
  dst.resize(boost::beast::detail::base64::encoded_size(_src.size()));
  const auto real_size = boost::beast::detail::base64::encode(dst.data(), _src.c_str(), _src.size());
  dst.resize(real_size);
  return dst;
}

/** Create the HTTP request for the caster. */
std::string
createHttpRequest(const std::string& _mount_point, const std::string& _user_name, const std::string& _password)
{
  // Build the HTTP GET request and standard headers for the selected mount point.
  std::string http_request = std::format(
    "GET /{} HTTP/1.0\r\n"
    "User-Agent: NTRIP str2str\r\n"
    "Accept: */*\r\n"
    "Connection: close\r\n",
    _mount_point);

  // Add HTTP Basic authentication when a user name is provided.
  if (!_user_name.empty()) {
    const auto basic_credentials = base64Encode(_user_name + ":" + _password);
    http_request += "Authorization: Basic " + basic_credentials + "\r\n";
  }

  return http_request + "\r\n";
}
}  // namespace

NtripClient::~NtripClient()
{
  closeSocket();
}

bool NtripClient::initialize(
  const char* _server_ip,
  int _server_port,
  const char* _mount_point,
  const char* _user_name,
  const char* _password,
  double _latitude,
  double _longitude)
{
  closeSocket();

  // Create the socket for TCP.
  socket_ = ::socket(AF_INET, SOCK_STREAM, 0);
  if (socket_ < 0) {
    std::cerr << "Failed to create a TCP socket for the NTRIP caster.\n";
    return false;
  }

  // Set the address of the NTRIP caster.
  server_addr_.sin_family = AF_INET;
  server_addr_.sin_port = htons(_server_port);
  const auto addr = ::inet_addr(_server_ip);
  if (addr != INADDR_NONE) {
    server_addr_.sin_addr.s_addr = addr;
  }
  else {
    const auto he = ::gethostbyname(_server_ip);
    if (!he || !he->h_addr_list[0]) {
      std::cerr << "Failed to resolve an IPv4 address for NTRIP caster '" << _server_ip
                << "'. Check the server address and DNS settings.\n";
      closeSocket();
      return false;
    }
    server_addr_.sin_addr = *reinterpret_cast<in_addr*>(he->h_addr_list[0]);
  }

  // Connect to the NTRIP caster.
  timeval timeout;
  timeout.tv_sec = 5;
  timeout.tv_usec = 0;
  if (!connectWithTimeout(socket_, reinterpret_cast<sockaddr*>(&server_addr_), sizeof(server_addr_), timeout)) {
    std::cerr << "Failed to establish a TCP connection to the NTRIP caster at " << _server_ip << ':' << _server_port
              << ".\n";
    closeSocket();
    return false;
  }

  // Request the configured mount point and check the caster's response.
  switch (checkMountPoint(_mount_point, _user_name, _password)) {
    case kNoError: {
      std::cout << "Successfully connected to the mount point.\n";
      return true;
    }
    case kSourceTableReturned: {
      // Receive the remaining source table until the caster closes the connection or reception fails.
      while (true) {
        const auto recv_size = ::recv(socket_, recv_buf_, kChunkSize, 0);
        if (recv_size <= 0) {
          break;
        }
        recv_deque_.insert(recv_deque_.end(), recv_buf_, recv_buf_ + recv_size);
      }

      // Parse the source table and list up to five mount points nearest to the client's position.
      const SourceTableReader source_table_reader(std::string(recv_deque_.begin(), recv_deque_.end()));
      const auto sorted_mount_points = source_table_reader.sortMountPoints(_latitude, _longitude);
      std::cout << "Recommended mount points:\n";
      for (size_t i = 0; i < std::min(sorted_mount_points.size(), 5UL); ++i) {
        std::cout << '\t' << sorted_mount_points[i] << '\n';
      }

      break;
    }
    case kAuthenticationFailure:
    case kRequestSendFailure:
    case kResponseReceiveFailure:
    case kConnectionClosed:
    case kUnexpectedResponse: {
      break;
    }
  }

  closeSocket();
  return false;
}

std::vector<std::vector<uint8_t>> NtripClient::receiveRtcmData()
{
  if (!isConnected()) {
    std::cerr << "Cannot receive RTCM data: the NTRIP client is not connected.\n";
    return {};
  }

  // Receive data from the mount point.
  while (true) {
    const auto recv_size = nonblockReceive(socket_, recv_buf_, kChunkSize, 0);
    if (recv_size == 0) {
      std::cerr << "NTRIP caster closed the connection while receiving RTCM data.\n";
      closeSocket();
      break;
    }
    if (recv_size < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        break;
      }
      std::cerr << "Failed to receive RTCM data from the NTRIP caster; closing the connection.\n";
      closeSocket();
      break;
    }
    recv_deque_.insert(recv_deque_.end(), recv_buf_, recv_buf_ + recv_size);
  }

  // Parse the received data.
  std::vector<std::vector<uint8_t>> packets;
  while (!recv_deque_.empty()) {
    scanner_.update(recv_deque_.front());
    recv_deque_.pop_front();
    if (scanner_.state() == RtcmScanner::kDone) {
      if (scanner_.hasValidChecksum()) {
        packets.emplace_back(scanner_.getPreamble(), scanner_.getEnd());
      }
      scanner_.reset();
    }
  }

  return packets;
}

bool NtripClient::sendNmeaGga(const std::string& _gga)
{
  std::string formatted = _gga;
  if (formatted.size() < 2 || formatted.substr(formatted.size() - 2) != "\r\n") {
    if (!formatted.empty() && formatted.back() == '\n') {
      formatted.pop_back();
    }
    formatted += "\r\n";
  }
  return sendData(formatted);
}

void NtripClient::closeSocket()
{
  if (socket_ >= 0) {
    ::close(socket_);
    socket_ = -1;
  }

  recv_deque_.clear();
  scanner_.reset();
}

bool NtripClient::sendData(const std::string& _data)
{
  if (!isConnected()) {
    std::cerr << "Cannot send data: the NTRIP client is not connected.\n";
    return false;
  }

  size_t sent_total = 0;
  while (sent_total < _data.size()) {
    const auto sent_size = ::send(socket_, _data.data() + sent_total, _data.size() - sent_total, MSG_NOSIGNAL);
    if (sent_size == 0) {
      std::cerr << "Sending data to the NTRIP caster made no progress (0 bytes sent); closing the connection.\n";
      closeSocket();
      return false;
    }
    if (sent_size < 0) {
      if (errno == EINTR) {
        continue;
      }
      else {
        std::cerr << "Failed to send data to the NTRIP caster; closing the connection.\n";
        closeSocket();
        return false;
      }
    }
    sent_total += sent_size;
  }

  return true;
}

NtripClient::CheckMountPointError
NtripClient::checkMountPoint(const std::string& _mount_point, const std::string& _user_name, const std::string& _password)
{
  // Build the stream request with the configured mount point and credentials.
  const auto http_request = createHttpRequest(_mount_point, _user_name, _password);

  // Send the request and verify that all bytes were transmitted.
  const auto sent_size = ::send(socket_, http_request.c_str(), http_request.size(), 0);
  if (sent_size < 0) {
    std::cerr << "Failed to send the HTTP stream request to the NTRIP caster.\n";
    return kRequestSendFailure;
  }
  if (sent_size != static_cast<ssize_t>(http_request.size())) {
    std::cerr << "Incomplete HTTP stream request to the NTRIP caster: sent " << sent_size << " of "
              << http_request.size() << " bytes.\n";
    return kRequestSendFailure;
  }

  // Get the response from the caster.
  const auto recv_size = ::recv(socket_, recv_buf_, kChunkSize, 0);
  if (recv_size < 0) {
    std::cerr << "Failed to receive the NTRIP caster's response to the HTTP stream request.\n";
    return kResponseReceiveFailure;
  }
  if (recv_size == 0) {
    std::cerr << "NTRIP caster closed the connection before sending a response to the HTTP stream request.\n";
    return kConnectionClosed;
  }

  // Keep the received bytes for subsequent source table or RTCM processing.
  recv_deque_.insert(recv_deque_.end(), recv_buf_, recv_buf_ + recv_size);
  const std::string response_str(recv_deque_.end() - recv_size, recv_deque_.end());

  // A source table was returned instead of the stream.
  if (response_str.contains("SOURCETABLE 200 OK")) {
    std::cerr << "NTRIP caster returned a source table instead of RTCM data for mount point '" << _mount_point
              << "'. Check the mount point name and availability.\n";
    return kSourceTableReturned;
  }

  if (response_str.contains("401")) {
    std::cerr << "NTRIP caster rejected authentication (401 Unauthorized) for mount point '" << _mount_point
              << "'. Check the user name, password, and access permissions.\n";
    return kAuthenticationFailure;
  }

  // `ICY 200 OK`, `HTTP/1.1 200 OK` and `HTTP/1.0 200 OK` all mean that the stream has started.
  if (
    response_str.contains("ICY 200 OK") || response_str.contains("HTTP/1.1 200 OK") ||
    response_str.contains("HTTP/1.0 200 OK") || response_str.contains("200 OK")) {
    const auto header_end = response_str.find("\r\n\r\n");
    if (header_end != std::string::npos) {
      auto pop_count = header_end + 4;
      if (pop_count > recv_deque_.size()) {
        pop_count = recv_deque_.size();
      }
      recv_deque_.erase(recv_deque_.begin(), recv_deque_.begin() + pop_count);
    }
    else {
      recv_deque_.clear();
    }
    return kNoError;
  }

  std::cerr << "Unexpected response from the NTRIP caster for mount point '" << _mount_point
            << "'; expected ICY 200 OK or HTTP 200 OK.\n";
  return kUnexpectedResponse;
}
}  // namespace tobas::ntrip
