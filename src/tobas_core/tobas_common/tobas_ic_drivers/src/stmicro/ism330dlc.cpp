// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ic_drivers/stmicro/ism330dlc.hpp"

#include <cstdint>
#include <cstring>
#include <iostream>

#include <tobas_std_tools/universal_constants.hpp>

namespace tobas::stm
{
ISM330DLC::ISM330DLC()
{
}

bool ISM330DLC::initialize(const char* _spi_device)
{
  constexpr uint32_t kSpiClockFreq = 10'000'000;  // The maximum SPI clock frequency is 10MHz.
  if (!spi_.initialize(_spi_device, kSpiClockFreq)) {
    return false;
  }

  if (!checkWhoAmI()) {
    return false;
  }

  // Set default full scales.
  if (!setAccelFullScale(fs_xl_t::FS_XL_2G)) {
    return false;
  }
  if (!setGyroFullScale(fs_g_t::FS_G_250DPS)) {
    return false;
  }

  // Enable BDU (Block Data Update).
  // Otherwise, data may be updated while multiple bytes are being read.
  if (!writeReg(REG_CTRL3_C, BDU | IF_INC)) {
    return false;
  }

  // Disable I2C.
  if (!writeReg(REG_CTRL4_C, I2C_DISABLE)) {
    return false;
  }

  return true;
}

bool ISM330DLC::setAccelOutputDataRate(odr_xl_t _odr)
{
  if (!readRegs(REG_CTRL1_XL, 1)) {
    return false;
  }

  auto ctrl1_xl = res_[0];
  ctrl1_xl &= 0b00001111;

  switch (_odr) {
    case odr_xl_t::ODR_XL_26HZ:
      ctrl1_xl |= ODR_XL_26HZ;
      break;
    case odr_xl_t::ODR_XL_52HZ:
      ctrl1_xl |= ODR_XL_52HZ;
      break;
    case odr_xl_t::ODR_XL_104HZ:
      ctrl1_xl |= ODR_XL_104HZ;
      break;
    case odr_xl_t::ODR_XL_208HZ:
      ctrl1_xl |= ODR_XL_208HZ;
      break;
    case odr_xl_t::ODR_XL_416HZ:
      ctrl1_xl |= ODR_XL_416HZ;
      break;
    case odr_xl_t::ODR_XL_833HZ:
      ctrl1_xl |= ODR_XL_833HZ;
      break;
    case odr_xl_t::ODR_XL_1666HZ:
      ctrl1_xl |= ODR_XL_1666HZ;
      break;
    case odr_xl_t::ODR_XL_3332HZ:
      ctrl1_xl |= ODR_XL_3332HZ;
      break;
    case odr_xl_t::ODR_XL_6664HZ:
      ctrl1_xl |= ODR_XL_6664HZ;
      break;
    default:
      std::cerr << "Invalid accelerometer output data rate type: " << static_cast<int>(_odr) << '\n';
      return false;
  }

  if (!writeReg(REG_CTRL1_XL, ctrl1_xl | LPF1_BW_SEL_4)) {  // Anti-aliasing
    return false;
  }

  return true;
}

bool ISM330DLC::setGyroOutputDataRate(odr_g_t _odr)
{
  if (!readRegs(REG_CTRL2_G, 1)) {
    return false;
  }

  auto ctrl2_g = res_[0];
  ctrl2_g &= 0b00001111;

  switch (_odr) {
    case odr_g_t::ODR_G_26HZ:
      ctrl2_g |= ODR_G_26HZ;
      break;
    case odr_g_t::ODR_G_52HZ:
      ctrl2_g |= ODR_G_52HZ;
      break;
    case odr_g_t::ODR_G_104HZ:
      ctrl2_g |= ODR_G_104HZ;
      break;
    case odr_g_t::ODR_G_208HZ:
      ctrl2_g |= ODR_G_208HZ;
      break;
    case odr_g_t::ODR_G_416HZ:
      ctrl2_g |= ODR_G_416HZ;
      break;
    case odr_g_t::ODR_G_833HZ:
      ctrl2_g |= ODR_G_833HZ;
      break;
    case odr_g_t::ODR_G_1666HZ:
      ctrl2_g |= ODR_G_1666HZ;
      break;
    case odr_g_t::ODR_G_3332HZ:
      ctrl2_g |= ODR_G_3332HZ;
      break;
    case odr_g_t::ODR_G_6664HZ:
      ctrl2_g |= ODR_G_6664HZ;
      break;
    default:
      std::cerr << "Invalid gyroscope output data rate type: " << static_cast<int>(_odr) << '\n';
      return false;
  }

  if (!writeReg(REG_CTRL2_G, ctrl2_g)) {
    return false;
  }

  return true;
}

bool ISM330DLC::setAccelFullScale(fs_xl_t _fs)
{
  if (!readRegs(REG_CTRL1_XL, 1)) {
    return false;
  }

  auto ctrl1_xl = res_[0];
  ctrl1_xl &= 0b11110011;

  switch (_fs) {
    case fs_xl_t::FS_XL_2G:
      ctrl1_xl |= FS_XL_2G;
      acc_scale_ = 0.061;
      break;
    case fs_xl_t::FS_XL_4G:
      ctrl1_xl |= FS_XL_4G;
      acc_scale_ = 0.122;
      break;
    case fs_xl_t::FS_XL_8G:
      ctrl1_xl |= FS_XL_8G;
      acc_scale_ = 0.244;
      break;
    case fs_xl_t::FS_XL_16G:
      ctrl1_xl |= FS_XL_16G;
      acc_scale_ = 0.488;
      break;
    default:
      std::cerr << "Invalid accelerometer full scale type: " << static_cast<int>(_fs) << '\n';
      return false;
  }

  if (!writeReg(REG_CTRL1_XL, ctrl1_xl)) {
    return false;
  }

  // LSB -> mg -> g -> m/s^2 (Linear acceleration sensitivity | 4.1 Mechanical characteristics)
  acc_scale_ *= 1e-3;
  acc_scale_ *= st::kGravity;

  return true;
}

bool ISM330DLC::setGyroFullScale(fs_g_t _fs)
{
  if (!readRegs(REG_CTRL2_G, 1)) {
    return false;
  }

  auto ctrl2_g = res_[0];
  ctrl2_g &= 0b11110001;

  switch (_fs) {
    case fs_g_t::FS_G_125DPS:
      ctrl2_g |= FS_G_125DPS;
      gyro_scale_ = 4.375;
      break;
    case fs_g_t::FS_G_250DPS:
      ctrl2_g |= FS_G_250DPS;
      gyro_scale_ = 8.75;
      break;
    case fs_g_t::FS_G_500DPS:
      ctrl2_g |= FS_G_500DPS;
      gyro_scale_ = 17.5;
      break;
    case fs_g_t::FS_G_1000DPS:
      ctrl2_g |= FS_G_1000DPS;
      gyro_scale_ = 35.0;
      break;
    case fs_g_t::FS_G_2000DPS:
      ctrl2_g |= FS_G_2000DPS;
      gyro_scale_ = 70.0;
      break;
    default:
      std::cerr << "Invalid gyroscope full scale type: " << static_cast<int>(_fs) << '\n';
      return false;
  }

  if (!writeReg(REG_CTRL2_G, ctrl2_g)) {
    return false;
  }

  // mdps -> dps -> rad/s (Angular rate sensitivity | 4.1 Mechanical characteristics)
  gyro_scale_ *= 1e-3;
  gyro_scale_ *= st::kDeg2Rad;

  return true;
}

bool ISM330DLC::readImu(double& _ax, double& _ay, double& _az, double& _gx, double& _gy, double& _gz)
{
  if (!readRegs(REG_OUTX_L_G, 12)) {
    return false;
  }

  // Convert to a signed 16-bit integer first to represent both positive and negative values.
  _gx = static_cast<double>(static_cast<int16_t>((res_[1] << 8) | res_[0])) * gyro_scale_;
  _gy = static_cast<double>(static_cast<int16_t>((res_[3] << 8) | res_[2])) * gyro_scale_;
  _gz = static_cast<double>(static_cast<int16_t>((res_[5] << 8) | res_[4])) * gyro_scale_;
  _ax = static_cast<double>(static_cast<int16_t>((res_[7] << 8) | res_[6])) * acc_scale_;
  _ay = static_cast<double>(static_cast<int16_t>((res_[9] << 8) | res_[8])) * acc_scale_;
  _az = static_cast<double>(static_cast<int16_t>((res_[11] << 8) | res_[10])) * acc_scale_;

  return true;
}

bool ISM330DLC::readRegs(uint8_t _addr, size_t _bytes)
{
  constexpr uint8_t kReadFlag = 0x80;
  tx_buf_[0] = _addr | kReadFlag;

  if (!spi_.transfer(tx_buf_, rx_buf_, _bytes + 1)) {
    return false;
  }

  std::memcpy(res_, rx_buf_ + 1, _bytes);

  return true;
}

bool ISM330DLC::writeReg(uint8_t _addr, uint8_t _data)
{
  tx_buf_[0] = _addr;
  tx_buf_[1] = _data;
  return spi_.transfer(tx_buf_, rx_buf_, 2);
}

bool ISM330DLC::checkWhoAmI()
{
  if (!readRegs(REG_WHO_AM_I, 1)) {
    return false;
  }

  if (res_[0] != WHO_AM_I) {
    std::cerr << "IMU is not recognized.\n";
    return false;
  }

  return true;
}
}  // namespace tobas::stm
