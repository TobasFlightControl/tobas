// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_mcu_driver/tobas_t2/pwm_batt_imu.hpp"

#include <cstring>
#include <format>

#include <tobas_std_tools/error.hpp>

namespace tobas::t2
{
PwmBattImu::PwmBattImu() : crc_(algo::CRC32Left::CRC_32)
{
  crc_.initialize();
}

bool PwmBattImu::initialize(const char* _spi_device)
{
  // Initialize the SPI device.
  if (!spi_.initialize(_spi_device, 12'000'000)) {
    return false;
  }

  // Set a no-operation command.
  tx_buf_[kCmdTypeIdx] = 0xFFFF;
  setTxCrc();

  // Discard the first response.
  if (!spi_.transfer(tx_buf_, rx_buf_, sizeof(tx_buf_))) {
    return false;
  }

  return true;
}

std::expected<void, std::string> PwmBattImu::transfer()
{
  // Transfer.
  if (!spi_.transfer(tx_buf_, rx_buf_, sizeof(tx_buf_))) {
    return std::unexpected("SPI transfer failed: " + st::strError());
  }

  // Check CRC.
  const uint32_t cs = (rx_buf_[kCrcIdx + 1] << 16) | rx_buf_[kCrcIdx];
  const auto cr = crc_.compute(reinterpret_cast<const uint8_t*>(rx_buf_), sizeof(uint16_t) * kCrcIdx);
  if (cs != cr) {
    return std::unexpected(std::format("CRC mismatch: received 0x{:08X}, computed 0x{:08X}.", cs, cr));
  }

  return {};
}

void PwmBattImu::setPwmPeriod(uint16_t* _period_us)
{
  tx_buf_[kCmdTypeIdx] = 0x0000;

  std::memcpy(tx_buf_ + 1, _period_us, sizeof(uint16_t) * kPwmChannels);

  setTxCrc();
}

void PwmBattImu::configureLowPassFilter(uint16_t _acc_cutoff, uint16_t _gyro_cutoff, uint16_t _dgyro_cutoff)
{
  tx_buf_[kCmdTypeIdx] = 0x0001;

  tx_buf_[1] = _acc_cutoff;
  tx_buf_[2] = _gyro_cutoff;
  tx_buf_[3] = _dgyro_cutoff;

  setTxCrc();
}

void PwmBattImu::configureRpmFilter(
  uint16_t _quality_factor,
  uint16_t _min_center_freq,
  uint16_t _fade_range,
  uint16_t _lpf_cutoff)
{
  tx_buf_[kCmdTypeIdx] = 0x0002;

  tx_buf_[1] = _quality_factor;
  tx_buf_[2] = _min_center_freq;
  tx_buf_[3] = _fade_range;
  tx_buf_[4] = _lpf_cutoff;

  setTxCrc();
}

void PwmBattImu::setTxCrc()
{
  const auto crc = crc_.compute(reinterpret_cast<const uint8_t*>(tx_buf_), sizeof(uint16_t) * kCrcIdx);
  tx_buf_[kCrcIdx] = crc & 0xFFFF;
  tx_buf_[kCrcIdx + 1] = (crc >> 16) & 0xFFFF;
}
}  // namespace tobas::t2
