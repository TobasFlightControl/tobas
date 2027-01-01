// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_sbus_driver/sbus.hpp"

#include <cstdint>
#include <functional>
#include <iomanip>
#include <iostream>

#include <boost/multiprecision/cpp_int.hpp>

#include <tobas_std_tools/console.hpp>

/** Format a byte as an uppercase hexadecimal stream expression. */
#define HEX_STREAM(_byte)                                                                                              \
  "0x" << std::setw(2) << std::setfill('0') << std::hex << std::uppercase << static_cast<int>(_byte) << std::dec

namespace tobas
{
namespace
{
bool isEndByte(uint8_t _byte)
{
  switch (_byte) {
    case 0x00:
    case 0x04:
    case 0x14:
    case 0x24:
    case 0x34:
      return true;
    default:
      return false;
  }
}
}  // namespace

SBUS::SBUS(std::function<void(const Packet&)> _packet_cb) : packet_cb_(_packet_cb)
{
}

SBUS::~SBUS()
{
  stop();
}

bool SBUS::initialize(const char* _device)
{
  if (!uart_.initialize(_device, true)) {
    return false;
  }

  if (!uart_.setBaudRate(100'000)) {
    return false;
  }

  if (!uart_.setDataBits(8)) {
    return false;
  }

  if (!uart_.setDoubleStopBit()) {
    return false;
  }

  if (!uart_.enableParity(linux::UartDev::kEven)) {
    return false;
  }

  // Bound each read so the receive thread can observe stop requests even without input.
  if (!uart_.setTimeout(0, 1)) {  // 100ms
    return false;
  }

  return true;
}

void SBUS::start()
{
  read_thread_ = std::jthread(std::bind_front(&SBUS::readThreadFunc, this));
}

void SBUS::stop()
{
  read_thread_.request_stop();
}

void SBUS::spin()
{
  if (read_thread_.joinable()) {
    read_thread_.join();
  }
}

void SBUS::readThreadFunc(std::stop_token _st)
{
  constexpr size_t kDataSize = 22;

  uint8_t start_byte, end_byte, flags;
  std::array<uint8_t, kDataSize> data;
  boost::multiprecision::uint256_t bits;

  const auto receive_byte = [this, &_st](uint8_t& _byte)
  {
    while (!_st.stop_requested()) {
      if (uart_.receive(&_byte, 1)) {
        return true;
      }
    }
    return false;
  };

  // Receive one byte at a time instead of in bulk.
  // The inverter or the Linux UART device may split the data unexpectedly.
  while (true) {
    // Start byte
    if (!receive_byte(start_byte)) {
      return;
    }
    PRINT_DEBUG("Start byte: " << HEX_STREAM(start_byte));
    if (start_byte != 0x0F) {
      continue;
    }

    // Data
    for (size_t i = 0; i < kDataSize; ++i) {
      if (!receive_byte(data[i])) {
        return;
      }
      PRINT_DEBUG("Data byte " << i + 1 << ": " << HEX_STREAM(data[i]));
    }

    // Flags
    if (!receive_byte(flags)) {
      return;
    }
    PRINT_DEBUG("Flags byte: " << HEX_STREAM(flags));

    // End byte
    if (!receive_byte(end_byte)) {
      return;
    }
    PRINT_DEBUG("End byte: " << HEX_STREAM(end_byte));
    if (!isEndByte(end_byte)) {
      std::cerr << "Invalid end byte: " << HEX_STREAM(end_byte) << '\n';
      continue;
    }

    // Decode data.
    bits = 0;
    for (size_t idx = 0; idx < kDataSize; ++idx) {
      bits |= (static_cast<boost::multiprecision::uint256_t>(data[idx]) << (8 * idx));
    }
    for (size_t ch = 0; ch < kChannelSize; ++ch) {
      constexpr size_t kChannelBits = 11;
      constexpr uint16_t kMask = (1 << kChannelBits) - 1;
      packet_.periods.at(ch) = ((bits >> (kChannelBits * ch)) & kMask).convert_to<uint16_t>();
    }

    // Decode flags
    packet_.ch17 = (flags >> 0) & 1;
    packet_.ch18 = (flags >> 1) & 1;
    packet_.frame_lost = (flags >> 2) & 1;
    packet_.failsafe = (flags >> 3) & 1;

    // Call user callback.
    packet_cb_(packet_);
  }
}
}  // namespace tobas
