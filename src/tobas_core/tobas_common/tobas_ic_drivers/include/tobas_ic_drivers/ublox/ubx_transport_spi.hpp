// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <vector>

#include <tobas_linux/spi_dev.hpp>

#include "./ubx_transport.hpp"

namespace tobas::ublox
{
class UbxTransportSpi final : public UbxTransport
{
public:
  explicit UbxTransportSpi(const char* _device);

  UbxTransportSpi(UbxTransportSpi&& _other) = delete;
  UbxTransportSpi& operator=(UbxTransportSpi&& _other) = delete;
  UbxTransportSpi(const UbxTransportSpi& _other) = delete;
  UbxTransportSpi& operator=(const UbxTransportSpi& _other) = delete;

  bool initialize() noexcept override;
  ssize_t transfer(const uint8_t* _tx_data, uint8_t* _rx_data, size_t _length) noexcept override;
  Interface interface() const noexcept override;

private:
  const char* device_;

  linux::SPIdev spi_;
  std::vector<uint8_t> idle_data_;  ///< Reusable idle bytes, extended only when a larger transfer is requested.
};
}  // namespace tobas::ublox
