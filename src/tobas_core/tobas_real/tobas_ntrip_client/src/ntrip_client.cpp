// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ntrip_client/ntrip_client.hpp"

#include <arpa/inet.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <condition_variable>
#include <exception>
#include <format>
#include <memory>
#include <mutex>
#include <utility>

#include <boost/beast/core/detail/base64.hpp>

#include "tobas_ntrip_client/source_table_reader.hpp"

using namespace std::chrono_literals;

namespace tobas::ntrip
{
namespace
{
using Clock = std::chrono::steady_clock;

/** Return whether initialization can continue without cancellation or deadline expiry. */
inline bool canContinue(Clock::time_point _deadline, const std::stop_token& _stop)
{
  return Clock::now() < _deadline && !_stop.stop_requested();
}

/** Wait for socket readiness within the initialization deadline, observing stop requests at least every 50 ms. */
bool waitForSocket(int _fd, short _events, Clock::time_point _deadline, std::stop_token _stop)
{
  while (canContinue(_deadline, _stop)) {
    const auto remaining = std::chrono::ceil<std::chrono::milliseconds>(_deadline - Clock::now());
    const auto wait_ms = static_cast<int>(std::clamp(remaining, 0ms, 50ms).count());
    pollfd descriptor = { _fd, _events, 0 };
    const auto result = ::poll(&descriptor, 1, wait_ms);
    if (result > 0) {
      return (descriptor.revents & (_events | POLLERR | POLLHUP)) != 0;
    }
    if (result < 0 && errno != EINTR) {
      return false;
    }
  }
  return false;
}

/** Connect a non-blocking socket within the initialization deadline. */
bool connectWithTimeout(
  int _fd,
  const sockaddr* _address,
  socklen_t _length,
  Clock::time_point _deadline,
  std::stop_token _stop)
{
  if (::connect(_fd, _address, _length) == 0) {
    return true;
  }
  if (errno != EINPROGRESS) {
    // `EINPROGRESS` means the nonblocking connection attempt is still running; other errors fail immediately.
    return false;
  }
  if (!waitForSocket(_fd, POLLOUT, _deadline, _stop)) {
    return false;
  }

  int error = 0;
  auto length = static_cast<socklen_t>(sizeof(error));
  return ::getsockopt(_fd, SOL_SOCKET, SO_ERROR, &error, &length) == 0 && error == 0;
}

/** Send the initial request, waiting only on the worker thread and using the shared deadline. */
bool sendRequest(int _fd, const std::string& _request, Clock::time_point _deadline, std::stop_token _stop)
{
  size_t sent = 0;
  while (sent < _request.size() && canContinue(_deadline, _stop)) {
    const auto size = ::send(_fd, _request.data() + sent, _request.size() - sent, MSG_NOSIGNAL);
    if (size > 0) {
      sent += size;
    }
    else if (size < 0 && errno == EINTR) {
      // A signal interrupted the send before any bytes were transferred; retry without advancing `sent`.
      continue;
    }
    else if (size < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      // The send buffer is full; wait for space within the initialization deadline before retrying.
      if (!waitForSocket(_fd, POLLOUT, _deadline, _stop)) {
        return false;
      }
    }
    else {
      return false;
    }
  }
  return sent == _request.size();
}

/** Receive initialization data within the shared deadline. */
ssize_t receiveResponse(int _fd, char* _buffer, size_t _size, Clock::time_point _deadline, std::stop_token _stop)
{
  while (canContinue(_deadline, _stop)) {
    const auto received = ::recv(_fd, _buffer, _size, 0);
    if (received >= 0) {
      return received;
    }
    if (errno == EINTR) {
      // A signal interrupted the receive; retry while observing the deadline and stop token.
      continue;
    }
    // `EAGAIN`/`EWOULDBLOCK` mean no data is available yet; wait for readability within the deadline.
    // Other receive errors, or a failed readiness wait, abort this receive operation.
    if ((errno != EAGAIN && errno != EWOULDBLOCK) || !waitForSocket(_fd, POLLIN, _deadline, _stop)) {
      return -1;
    }
  }
  return -1;
}

/** Resolve IPv4 with request state shared only by this call and its isolated DNS task. */
bool resolveAddress(const std::string& _host, Clock::time_point _deadline, std::stop_token _stop, uint32_t& _address)
{
  // Parse numeric IPv4 addresses directly to avoid an unnecessary DNS lookup.
  in_addr numeric_address;
  if (::inet_pton(AF_INET, _host.c_str(), &numeric_address) == 1) {
    _address = numeric_address.s_addr;
    return true;
  }

  struct AddressResolution
  {
    std::mutex mutex;
    std::condition_variable_any condition;
    uint32_t address = 0;
    bool completed = false;
    bool success = false;
  };
  const auto request = std::make_shared<AddressResolution>();

  // `getaddrinfo()` can block without observing our deadline or stop token.
  // Run it separately so the initialization thread can stop waiting on time.
  std::thread resolver(
    [request, _host]
    {
      addrinfo hints{};
      hints.ai_family = AF_INET;
      hints.ai_socktype = SOCK_STREAM;
      addrinfo* result = nullptr;
      const auto error = ::getaddrinfo(_host.c_str(), nullptr, &hints, &result);
      {
        // Protect the result and completion flag from concurrent access by the waiting initialization thread.
        const std::lock_guard lock(request->mutex);
        request->success = (error == 0) && result;
        if (request->success) {
          request->address = reinterpret_cast<const sockaddr_in*>(result->ai_addr)->sin_addr.s_addr;
        }
        request->completed = true;
      }
      if (result) {
        ::freeaddrinfo(result);
      }
      request->condition.notify_all();
    });
  resolver.detach();

  // Use the same mutex to check completion and read the result without races or missed wakeups.
  // `wait_until()` releases it while waiting and reacquires it before returning.
  std::unique_lock lock(request->mutex);
  if (!request->condition.wait_until(lock, _stop, _deadline, [&request] { return request->completed; })) {
    return false;
  }
  if (!request->success) {
    return false;
  }
  _address = request->address;
  return true;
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
  disconnect();
}

void NtripClient::disconnect()
{
  initialize_thread_.request_stop();
  if (initialize_thread_.joinable()) {
    initialize_thread_.join();
  }

  closeSocket();
}

void NtripClient::initialize(
  const std::string& _server_ip,
  uint16_t _server_port,
  const std::string& _mount_point,
  const std::string& _user_name,
  const std::string& _password,
  double _latitude,
  double _longitude,
  std::chrono::milliseconds _timeout,
  const std::function<void(const std::expected<void, std::string>&)>& _callback)
{
  // Atomically transition from disconnected to initializing so concurrent calls cannot start duplicate workers.
  auto expected = Status::kDisconnected;
  if (!status_.compare_exchange_strong(expected, Status::kInitializing)) {
    return;
  }

  // Use one deadline for DNS resolution, TCP connection, and the mount point handshake.
  const auto deadline = Clock::now() + _timeout;

  // Run initialization in a worker and report completion through the supplied callback.
  initialize_thread_ = std::jthread(
    [this, _server_ip, _server_port, _mount_point, _user_name, _password, _latitude, _longitude, deadline, _callback](
      std::stop_token _stop)
    {
      // Perform DNS resolution, TCP connection, and the mount point handshake with the shared deadline.
      const auto result = initializeImpl(
        _server_ip, _server_port, _mount_point, _user_name, _password, _latitude, _longitude, deadline, _stop);

      // Mark a successful connection as ready before the callback; close the socket if initialization failed.
      if (result) {
        status_.store(Status::kConnected);
      }
      else {
        closeSocket();
      }

      // Invoke the completion callback on this worker thread unless the caller requested disconnection.
      if (!_stop.stop_requested()) {
        _callback(result);
      }

      // Allow a failed attempt to be retried only after its completion callback has returned.
      if (!result) {
        status_.store(Status::kDisconnected);
      }
    });
}

std::expected<std::vector<uint8_t>, std::string> NtripClient::receiveRtcmData()
{
  if (status() != Status::kConnected) {
    return std::unexpected("Cannot receive RTCM data: the NTRIP client is not connected.");
  }

  // Receive data from the mount point.
  while (true) {
    const auto recv_size = ::recv(socket_, recv_buf_, kChunkSize, 0);
    if (recv_size == 0) {
      // For a nonzero receive size, zero means EOF even on a nonblocking TCP socket.
      // No more RTCM data can arrive; close immediately and intentionally discard unparsed buffered data.
      closeSocket();
      return std::unexpected("NTRIP caster closed the connection while receiving RTCM data.");
    }
    if (recv_size < 0) {
      if (errno == EINTR) {
        // A signal interrupted this call; retry because this does not indicate a broken connection.
        continue;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) {
        // No data is available right now; this is not EOF.
        break;
      }
      closeSocket();
      return std::unexpected("Failed to receive RTCM data from the NTRIP caster; connection closed.");
    }
    recv_deque_.insert(recv_deque_.end(), recv_buf_, recv_buf_ + recv_size);
  }

  // Return only the oldest valid frame, leaving later bytes in the deque for subsequent calls.
  while (!recv_deque_.empty()) {
    scanner_.update(recv_deque_.front());
    recv_deque_.pop_front();
    if (scanner_.state() == RtcmScanner::kDone) {
      if (scanner_.hasValidChecksum()) {
        std::vector<uint8_t> packet(scanner_.getPreamble(), scanner_.getEnd());
        scanner_.reset();
        return packet;
      }
      scanner_.reset();
    }
  }

  return std::vector<uint8_t>{};
}

std::expected<void, std::string> NtripClient::sendNmeaGga(const std::string& _gga)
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

std::expected<void, std::string> NtripClient::initializeImpl(
  const std::string& _server_ip,
  uint16_t _server_port,
  const std::string& _mount_point,
  const std::string& _user_name,
  const std::string& _password,
  double _latitude,
  double _longitude,
  Clock::time_point _deadline,
  std::stop_token _stop)
{
  // Set the caster's IPv4 address and TCP port, resolving the hostname when necessary.
  sockaddr_in server_address{};
  server_address.sin_family = AF_INET;
  server_address.sin_port = ::htons(_server_port);
  if (!resolveAddress(_server_ip, _deadline, _stop, server_address.sin_addr.s_addr)) {
    return std::unexpected(std::format("Failed to resolve an IPv4 address for NTRIP caster '{}'.", _server_ip));
  }

  // Create a nonblocking TCP socket and connect to the caster using the shared deadline.
  // Keep it nonblocking for all subsequent sends and receives.
  socket_ = ::socket(AF_INET, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (socket_ < 0) {
    return std::unexpected("Failed to create a TCP socket for the NTRIP caster.");
  }
  if (!connectWithTimeout(
        socket_, reinterpret_cast<const sockaddr*>(&server_address), sizeof(server_address), _deadline, _stop)) {
    return std::unexpected(
      std::format("Failed to establish a TCP connection to the NTRIP caster at {}:{}.", _server_ip, _server_port));
  }

  // Build and send the mount point request, including credentials when provided.
  const auto request = createHttpRequest(_mount_point, _user_name, _password);
  if (!sendRequest(socket_, request, _deadline, _stop)) {
    return std::unexpected("Failed to send the HTTP stream request to the NTRIP caster.");
  }

  // Receive and validate the caster's response while limiting header growth.
  constexpr size_t kMaxHeaderSize = 64 * 1024;
  std::string response;
  while (response.size() < kMaxHeaderSize) {
    // Append the next response chunk, failing on receive errors or a premature connection close.
    const auto received = receiveResponse(socket_, recv_buf_, kChunkSize, _deadline, _stop);
    if (received < 0) {
      return std::unexpected("Failed to receive the NTRIP caster's response.");
    }
    if (received == 0) {
      return std::unexpected("NTRIP caster closed the connection before completing its response.");
    }
    response.append(recv_buf_, received);

    // Wait for a complete status line before extracting it from the accumulated response.
    const auto line_end = response.find("\r\n");
    if (line_end == std::string::npos) {
      continue;
    }
    const auto status = response.substr(0, line_end);

    // Recommend nearby mount points when the caster returns a source table instead of RTCM data.
    if (status.starts_with("SOURCETABLE 200 OK")) {
      auto error = std::format("NTRIP caster returned a source table for mount point '{}'.", _mount_point);

      // Read until the source table terminator or connection close, respecting the deadline and size limit.
      constexpr size_t kMaxTableSize = 4 * 1024 * 1024;
      auto table = std::move(response);
      while (table.find("ENDSOURCETABLE") == std::string::npos) {
        if (!canContinue(_deadline, _stop)) {
          return std::unexpected(error + " Source table reception was cancelled or timed out.");
        }
        if (table.size() >= kMaxTableSize) {
          return std::unexpected(error + " Source table exceeded the size limit.");
        }
        const auto table_received = receiveResponse(socket_, recv_buf_, kChunkSize, _deadline, _stop);
        if (table_received < 0) {
          return std::unexpected(error + " Failed to receive the source table.");
        }
        if (table_received == 0) {
          break;
        }
        table.append(recv_buf_, table_received);
      }

      // Parse the source table and list up to five mount points nearest to the provided position.
      const SourceTableReader reader(table);
      const auto mount_points = reader.sortMountPoints(_latitude, _longitude);
      error += "\nRecommended mount points:";
      for (size_t i = 0; i < std::min(mount_points.size(), 5UL); ++i) {
        error += "\n\t" + mount_points[i];
      }
      return std::unexpected(std::move(error));
    }

    // Reject authentication failures and responses that do not indicate a successful stream request.
    if (status.contains("401")) {
      return std::unexpected(std::format("NTRIP caster rejected authentication for mount point '{}'.", _mount_point));
    }
    if (!status.contains("200 OK")) {
      return std::unexpected("Unexpected response from the NTRIP caster: " + status);
    }

    // Strip HTTP headers or the ICY status line and retain any RTCM bytes already received.
    auto data_start = line_end + 2;
    const auto header_end = response.find("\r\n\r\n");
    if (status.starts_with("HTTP/")) {
      if (header_end == std::string::npos) {
        continue;
      }
      data_start = header_end + 4;
    }
    else if (header_end != std::string::npos) {
      data_start = header_end + 4;
    }
    recv_deque_.assign(response.begin() + data_start, response.end());
    return {};
  }

  return std::unexpected("NTRIP response headers exceeded the size limit.");
}

void NtripClient::closeSocket()
{
  if (socket_ >= 0) {
    ::close(socket_);
    socket_ = -1;
  }

  recv_deque_.clear();
  scanner_.reset();

  // Keep initialization active until its failure callback has returned.
  auto expected = Status::kConnected;
  status_.compare_exchange_strong(expected, Status::kDisconnected);
}

std::expected<void, std::string> NtripClient::sendData(const std::string& _data)
{
  if (status() != Status::kConnected) {
    return std::unexpected("Cannot send data: the NTRIP client is not connected.");
  }

  // Handle partial sends and interrupted calls; close the connection if sending fails.
  // The nonblocking socket never waits for send-buffer space, but this loop has no overall time limit.
  size_t sent_total = 0;
  while (sent_total < _data.size()) {
    const auto sent_size = ::send(socket_, _data.data() + sent_total, _data.size() - sent_total, MSG_NOSIGNAL);
    if (sent_size == 0) {
      // A nonempty TCP send normally returns a positive count or -1, including in nonblocking mode.
      // Treat an unexpected zero as failure to prevent a loop with no progress.
      closeSocket();
      return std::unexpected("Sending data to the NTRIP caster made no progress (0 bytes sent); connection closed.");
    }
    if (sent_size < 0) {
      if (errno == EINTR) {
        // A signal interrupted the send before any data was transferred; retry without advancing the offset.
        continue;
      }
      else {
        closeSocket();
        return std::unexpected("Failed to send data to the NTRIP caster; connection closed.");
      }
    }
    sent_total += sent_size;
  }

  return {};
}
}  // namespace tobas::ntrip
