// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_ic_drivers/jre30.hpp"

#include <functional>
#include <iostream>

namespace tobas::driver
{
size_t JRE30Packet_A::packetSize() const
{
  return 16;
}

void JRE30Packet_A::decode(uint8_t* _buf)
{
  protocol_version = _buf[2];
  frame_count = _buf[3];

  const uint16_t dist_lsb = (_buf[4] << 8) | _buf[5];
  distance = dist_lsb * 0.01;

  const uint16_t strength_lsb = (_buf[10] << 8) | _buf[11];
  strength = strength_lsb * 1.0;

  const uint16_t status = (_buf[12] << 8) | _buf[13];
  gain = (status >> 0) & 1;
  ntrk = (status >> 1) & 1;
  fail = (status >> 3) & 1;
}

size_t JRE30Packet_B::packetSize() const
{
  return 32;
}

void JRE30Packet_B::decode(uint8_t* _buf)
{
  (void)_buf;
  // TODO
}

size_t JRE30Packet_C::packetSize() const
{
  return 48;
}

void JRE30Packet_C::decode(uint8_t* _buf)
{
  (void)_buf;
  // TODO
}

JRE30::JRE30(std::function<void(std::shared_ptr<const JRE30Packet>)> _packet_cb)
  : packet_cb_(_packet_cb), crc_(algo::CRC16Right::CRC_16_CCITT, 0xFFFF, 0xFFFF)
{
  crc_.initialize();

  packet_a_ = std::make_shared<JRE30Packet_A>();
  packet_b_ = std::make_shared<JRE30Packet_B>();
  packet_c_ = std::make_shared<JRE30Packet_C>();
}

JRE30::~JRE30()
{
  stop();
}

bool JRE30::initialize(const char* _uart_device)
{
  if (!uart_.initialize(_uart_device, true)) {
    return false;
  }

  if (!uart_.setBaudRate(460'800)) {
    return false;
  }

  if (!uart_.setDataBits(8)) {
    return false;
  }

  if (!uart_.setSingleStopBit()) {
    return false;
  }

  if (!uart_.disableParity()) {
    return false;
  }

  return true;
}

void JRE30::start()
{
  read_thread_ = std::jthread(std::bind_front(&JRE30::readThreadFunc, this));
}

void JRE30::stop()
{
  read_thread_.request_stop();
}

void JRE30::spin()
{
  if (read_thread_.joinable()) {
    read_thread_.join();
  }
}

void JRE30::readThreadFunc(std::stop_token _st)
{
  while (!_st.stop_requested()) {
    // Header
    if (!uart_.receive(buf_ + 0, 1)) {
      continue;
    }
    if (buf_[0] != 'R') {
      continue;
    }

    if (!uart_.receive(buf_ + 1, 1)) {
      continue;
    }

    switch (buf_[1]) {
      case 'A':
        packet_ = std::static_pointer_cast<JRE30Packet>(packet_a_);
        break;
      case 'B':
        packet_ = std::static_pointer_cast<JRE30Packet>(packet_b_);
        break;
      case 'C':
        packet_ = std::static_pointer_cast<JRE30Packet>(packet_c_);
        break;
      default:
        continue;
    }

    for (size_t i = 2; i < packet_->packetSize(); ++i) {
      if (!uart_.receive(buf_ + i, 1)) {
        continue;
      }
    }

    if (!checkCRC()) {
      continue;
    }

    packet_->decode(buf_);
    packet_cb_(packet_);
  }
}

bool JRE30::checkCRC() const
{
  const auto packet_size = packet_->packetSize();

  const uint16_t cs = crc_.compute(buf_, packet_size - 2);
  const uint16_t cr = (buf_[packet_size - 1] << 8) | buf_[packet_size - 2];

  if (cs != cr) {
    std::cerr << "CRC failed: " << std::hex << std::uppercase << cs << " != " << cr << std::dec << '\n';
    return false;
  }

  return true;
}
}  // namespace tobas::driver
