// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_mcu_driver/tobas_t1/pwm.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <cstring>

namespace tobas::t1
{
PWM::PWM() : crc_(algo::CRC32Left::CRC_32)
{
  crc_.initialize();
}

bool PWM::initialize(const char* _spi_device)
{
  if (!spi_.initialize(_spi_device, 50'000'000)) {
    return false;
  }

  return true;
}

void PWM::setPeriod(size_t _ch, uint16_t _period_us)
{
  assert(_ch < kChannelSize);
  tx_buf_[_ch] = std::min<uint16_t>(_period_us, 2500);
}

bool PWM::transfer()
{
  // Compute CRC.
  const auto crc = crc_.compute(reinterpret_cast<const uint8_t*>(tx_buf_), sizeof(uint16_t) * kChannelSize);
  std::memcpy(tx_buf_ + kChannelSize, &crc, sizeof(crc));

  // Transfer.
  if (!spi_.transfer(tx_buf_, rx_buf_, sizeof(tx_buf_))) {
    return false;
  }

  return true;
}
}  // namespace tobas::t1
