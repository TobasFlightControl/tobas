// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <sys/types.h>

#include <cstddef>
#include <cstdint>

namespace tobas::ublox
{
class UbxTransport
{
public:
  enum class Interface
  {
    SPI,
    UART,
  };

  explicit UbxTransport() = default;

  UbxTransport(UbxTransport&& _other) = delete;
  UbxTransport& operator=(UbxTransport&& _other) = delete;
  UbxTransport(const UbxTransport& _other) = delete;
  UbxTransport& operator=(const UbxTransport& _other) = delete;

  virtual ~UbxTransport() = default;

  virtual bool initialize() noexcept = 0;

  /**
   * Send `_length` bytes synchronously and receive up to `_length` bytes into `_rx_data`.
   * Both buffers must hold `_length` bytes.
   * With `_tx_data == nullptr`, poll for incoming data without transmitting user data.
   * Receive available data without waiting for a reply.
   *
   * @return The received byte count (possibly zero), or -1 on failure.
   */
  virtual ssize_t transfer(const uint8_t* _tx_data, uint8_t* _rx_data, size_t _length) noexcept = 0;

  virtual Interface interface() const noexcept = 0;
};
}  // namespace tobas::ublox
