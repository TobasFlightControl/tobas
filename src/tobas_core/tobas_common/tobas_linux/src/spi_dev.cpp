// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_linux/spi_dev.hpp"

#include <fcntl.h>
#include <sys/ioctl.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>

namespace tobas::linux
{
SpiDev::SpiDev() noexcept
{
}

SpiDev::~SpiDev() noexcept
{
  if (spi_fd_ >= 0) {
    ::close(spi_fd_);
  }
}

bool SpiDev::initialize(const char* _spi_dev, uint32_t _speed_hz, uint8_t _bits_per_word) noexcept
{
  spi_fd_ = ::open(_spi_dev, O_RDWR);
  if (spi_fd_ < 0) {
    return false;
  }

  std::memset(&spi_transfer_, 0, sizeof(spi_ioc_transfer));
  spi_transfer_.speed_hz = _speed_hz;
  spi_transfer_.bits_per_word = _bits_per_word;
  spi_transfer_.delay_usecs = 0;

  return true;
}

bool SpiDev::transfer(const void* _tx_buf, void* _rx_buf, uint32_t _length) noexcept
{
  // Treat an empty transfer as successful without calling `ioctl()`.
  if (_length == 0) {
    return true;
  }

  auto transfer = spi_transfer_;
  transfer.tx_buf = reinterpret_cast<std::uintptr_t>(_tx_buf);
  transfer.rx_buf = reinterpret_cast<std::uintptr_t>(_rx_buf);
  transfer.len = _length;
  return ::ioctl(spi_fd_, SPI_IOC_MESSAGE(1), &transfer) >= 0;
}
}  // namespace tobas::linux
