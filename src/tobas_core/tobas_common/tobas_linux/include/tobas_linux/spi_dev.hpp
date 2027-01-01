// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <linux/spi/spidev.h>

#include <cstdint>

namespace tobas::linux
{
class SpiDev
{
public:
  explicit SpiDev() noexcept;

  SpiDev(SpiDev&& _other) = delete;
  SpiDev& operator=(SpiDev&& _other) = delete;
  SpiDev(const SpiDev& _other) = delete;
  SpiDev& operator=(const SpiDev& _other) = delete;

  ~SpiDev() noexcept;

  bool initialize(const char* _spi_dev, uint32_t _speed_hz, uint8_t _bits_per_word = 8) noexcept;

  /** Transmit and receive using the specified buffers for this transfer. */
  bool transfer(const void* _tx_buf, void* _rx_buf, uint32_t _length) noexcept;

private:
  spi_ioc_transfer spi_transfer_;
  int spi_fd_ = -1;
};
}  // namespace tobas::linux
