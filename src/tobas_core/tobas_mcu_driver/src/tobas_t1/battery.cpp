// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_mcu_driver/tobas_t1/battery.hpp"

#include <bit>
#include <thread>

using namespace std::chrono_literals;

namespace tobas::t1
{
Battery::Battery()
{
}

bool Battery::initialize(const char* _spi_device)
{
  if (!spi_.initialize(_spi_device, 30'000'000)) {
    return false;
  }

  // Discard the initial data.
  for (int _ = 0; _ < 10; ++_) {
    std::this_thread::sleep_for(1ms);
    if (!spi_.transfer(tx_buf_, rx_buf_, sizeof(tx_buf_))) {
      return false;
    }
  }

  return true;
}

bool Battery::read(float& _voltage, float& _current)
{
  if (!spi_.transfer(tx_buf_, rx_buf_, sizeof(tx_buf_))) {
    return false;
  }

  _voltage = std::bit_cast<float>(rx_buf_[0]);
  _current = std::bit_cast<float>(rx_buf_[1]);

  return true;
}
}  // namespace tobas::t1
