// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <array>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <ranges>
#include <thread>

#include <tobas_mcu_driver/tobas_t1/pwm.hpp>

using namespace std::chrono_literals;

int main(int _argc, char* _argv[])
{
  // Parse arguments.
  if (_argc != 2) {
    std::cerr << "Usage: " << _argv[0] << " <SPI Device>\n";
    return EXIT_FAILURE;
  }
  const auto device = _argv[1];

  tobas::t1::PWM pwm;
  if (!pwm.initialize(device)) {
    std::cerr << "Failed to initialize PWM driver.\n";
    return EXIT_FAILURE;
  }

  while (true) {
    for (const auto [ch, period] : std::views::enumerate(std::array{ 0, 100, 200, 400, 800, 1200, 1600, 2000 })) {
      pwm.setPeriod(ch, period);
    }

    if (!pwm.transfer()) {
      std::cerr << "Failed to command PWM periods.\n";
      continue;
    }

    std::this_thread::sleep_for(100ms);
  }

  return EXIT_SUCCESS;
}
