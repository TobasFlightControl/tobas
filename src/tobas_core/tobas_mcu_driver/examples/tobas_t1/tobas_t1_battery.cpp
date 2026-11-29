// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <chrono>
#include <cstdlib>
#include <iostream>
#include <thread>

#include "tobas_mcu_driver/tobas_t1/battery.hpp"

using namespace std::chrono_literals;

int main(int _argc, char* _argv[])
{
  // Parse arguments.
  if (_argc != 2) {
    std::cerr << "Usage: " << _argv[0] << " <SPI Device>\n";
    return EXIT_FAILURE;
  }
  const auto device = _argv[1];

  tobas::t1::Battery battery;
  float voltage, current;

  if (!battery.initialize(device)) {
    std::cerr << "Failed to initialize ADC.\n";
    return EXIT_FAILURE;
  }

  while (true) {
    if (!battery.read(voltage, current)) {
      std::cerr << "Failed to read battery status.\n";
      continue;
    }

    std::cout << "Voltage [V]: " << voltage << '\n';
    std::cout << "Current [A]: " << current << '\n';

    std::this_thread::sleep_for(10ms);
  }

  return EXIT_SUCCESS;
}
