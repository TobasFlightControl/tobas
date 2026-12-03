// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ic_drivers/ublox/ubx_transport_spi.hpp"

namespace tobas::ublox
{
UbxTransportSpi::UbxTransportSpi(const char* _device) : device_(_device)
{
}

bool UbxTransportSpi::initialize() noexcept
{
  constexpr uint32_t kSpiClockFreq = 5'500'000;  // Maximum SPI clock frequency for NEO-M8N and ZED-F9P.
  return spi_.initialize(device_, kSpiClockFreq);
}

ssize_t UbxTransportSpi::transfer(const uint8_t* _tx_data, uint8_t* _rx_data, size_t _length) noexcept
{
  // Send `0xFF` idle bytes when polling without a transmit buffer.
  if (!_tx_data) {
    if (idle_data_.size() < _length) {
      idle_data_.resize(_length, 0xFF);
    }
    _tx_data = idle_data_.data();
  }

  // Transmit and receive data simultaneously in a single synchronous transfer.
  if (!spi_.transfer(_tx_data, _rx_data, static_cast<uint32_t>(_length))) {
    return -1;
  }

  return static_cast<ssize_t>(_length);
}

UbxTransport::Interface UbxTransportSpi::interface() const noexcept
{
  return Interface::SPI;
}
}  // namespace tobas::ublox
