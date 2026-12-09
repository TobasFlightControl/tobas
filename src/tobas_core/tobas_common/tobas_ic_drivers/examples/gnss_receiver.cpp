// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include <cstddef>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <string_view>
#include <utility>

#include <tobas_ic_drivers/ublox/gnss_receiver.hpp>
#include <tobas_ic_drivers/ublox/ubx_payload.hpp>
#include <tobas_ic_drivers/ublox/ubx_transport_spi.hpp>
#include <tobas_ic_drivers/ublox/ubx_transport_uart.hpp>
#include <tobas_ic_drivers/ublox/ubx_types.hpp>

int main(int _argc, char* _argv[])
{
  if (_argc != 3) {
    const auto filename = _argv[0];
    std::cerr << "Usage: " << filename << " <Interface> <Device>\n";
    return EXIT_FAILURE;
  }

  std::unique_ptr<tobas::ublox::UbxTransport> transport;

  const std::string_view interface(_argv[1]);
  const auto device = _argv[2];
  if (interface == "spi") {
    transport = std::make_unique<tobas::ublox::UbxTransportSpi>(device);
  }
  else if (interface == "uart") {
    transport = std::make_unique<tobas::ublox::UbxTransportUart>(device);
  }
  else {
    std::cerr << "Unsupported interface: " << interface << " (expected 'spi' or 'uart')\n";
    return EXIT_FAILURE;
  }

  tobas::ublox::GnssReceiver gnss(std::move(transport));

  tobas::ublox::payload::NAV_COV nav_cov;
  tobas::ublox::payload::NAV_HPPOSLLH nav_hpposllh;
  tobas::ublox::payload::NAV_POSLLH nav_posllh;
  tobas::ublox::payload::NAV_PVT nav_pvt;
  tobas::ublox::payload::NAV_SAT nav_sat;
  tobas::ublox::payload::NAV_STATUS nav_status;
  tobas::ublox::payload::NAV_TIMEGPS nav_timegps;
  tobas::ublox::payload::NAV_VELNED nav_velned;
  tobas::ublox::payload::RXM_COR rxm_cor;
  tobas::ublox::payload::RXM_RTCM rxm_rtcm;

  std::cout << "Initializing GNSS device.\n";
  if (!gnss.initialize()) {
    std::cerr << "Failed to initialize GNSS driver.\n";
    return EXIT_FAILURE;
  }

  // Enable GNSS.
  std::cout << "Enabling GNSS.\n";
  if (!gnss.enableGps()) {
    std::cerr << "Failed to enable GPS.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableSbas()) {
    std::cerr << "Failed to enable SBAS.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.disableGalileo()) {
    std::cerr << "Failed to disable Galileo.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.disableBeiDou()) {
    std::cerr << "Failed to disable BeiDou.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableQzss()) {
    std::cerr << "Failed to enable QZSS.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.disableGlonass()) {
    std::cerr << "Failed to disable GLONASS.\n";
    return EXIT_FAILURE;
  }

  // Enable messages.
  std::cout << "Enabling messages.\n";
  if (!gnss.enableMessage(tobas::ublox::UbxNavId::COV, true)) {
    std::cerr << "Failed to enable UBX-NAV-COV message.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableMessage(tobas::ublox::UbxNavId::HPPOSLLH, true)) {
    std::cerr << "Failed to enable UBX-NAV-HPPOSLLH message.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableMessage(tobas::ublox::UbxNavId::POSLLH, true)) {
    std::cerr << "Failed to enable UBX-NAV-POSLLH message.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableMessage(tobas::ublox::UbxNavId::PVT, true)) {
    std::cerr << "Failed to enable UBX-NAV-PVT message.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableMessage(tobas::ublox::UbxNavId::SAT, true)) {
    std::cerr << "Failed to enable UBX-NAV-SAT message.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableMessage(tobas::ublox::UbxNavId::STATUS, true)) {
    std::cerr << "Failed to enable UBX-NAV-STATUS message.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableMessage(tobas::ublox::UbxNavId::TIMEGPS, true)) {
    std::cerr << "Failed to enable UBX-NAV-TIMEGPS message.\n";
    return EXIT_FAILURE;
  }
  if (!gnss.enableMessage(tobas::ublox::UbxNavId::VELNED, true)) {
    std::cerr << "Failed to enable UBX-NAV-VELNED message.\n";
    return EXIT_FAILURE;
  }

  switch (gnss.getModule()) {
    case tobas::ublox::GnssReceiver::Module::ZED_F9P:
      if (!gnss.enableMessage(tobas::ublox::UbxRxmId::RTCM, true)) {
        std::cerr << "Failed to enable UBX-RXM-RTCM.\n";
        return EXIT_FAILURE;
      }
      break;
    case tobas::ublox::GnssReceiver::Module::ZED_X20P:
      if (!gnss.enableMessage(tobas::ublox::UbxRxmId::COR, true)) {
        std::cerr << "Failed to enable UBX-RXM-COR.\n";
        return EXIT_FAILURE;
      }
      break;
  }

  std::cout << "Initial configuration finished successfully.\n";

  while (true) {
    if (!gnss.receiveMessage(true)) {
      std::cerr << "Failed to receive a GNSS message.\n";
      return EXIT_FAILURE;
    }

    if (gnss.latestClass() == tobas::ublox::UbxClass::NAV) {
      const auto id = static_cast<tobas::ublox::UbxNavId>(gnss.latestId());
      if (id == tobas::ublox::UbxNavId::COV) {
        nav_cov.decode(gnss.payload());
        std::cout << "[UBX-NAV-COV]\n";
        std::cout << nav_cov << '\n';
      }
      else if (id == tobas::ublox::UbxNavId::HPPOSLLH) {
        nav_hpposllh.decode(gnss.payload());
        std::cout << "[UBX-NAV-HPPOSLLH]\n";
        std::cout << nav_hpposllh << '\n';
      }
      else if (id == tobas::ublox::UbxNavId::POSLLH) {
        nav_posllh.decode(gnss.payload());
        std::cout << "[UBX-NAV-POSLLH]\n";
        std::cout << nav_posllh << '\n';
      }
      else if (id == tobas::ublox::UbxNavId::PVT) {
        nav_pvt.decode(gnss.payload());
        std::cout << "[UBX-NAV-PVT]\n";
        std::cout << nav_pvt << '\n';
      }
      else if (id == tobas::ublox::UbxNavId::SAT) {
        nav_sat.decode(gnss.payload());
        std::cout << "[UBX-NAV-SAT]\n";
        std::cout << nav_sat << '\n';
      }
      else if (id == tobas::ublox::UbxNavId::STATUS) {
        nav_status.decode(gnss.payload());
        std::cout << "[UBX-NAV-STATUS]\n";
        std::cout << nav_status << '\n';
      }
      else if (id == tobas::ublox::UbxNavId::TIMEGPS) {
        nav_timegps.decode(gnss.payload());
        std::cout << "[UBX-NAV-TIMEGPS]\n";
        std::cout << nav_timegps << '\n';
      }
      else if (id == tobas::ublox::UbxNavId::VELNED) {
        nav_velned.decode(gnss.payload());
        std::cout << "[UBX-NAV-VELNED]\n";
        std::cout << nav_velned << '\n';
      }
    }
    else if (gnss.latestClass() == tobas::ublox::UbxClass::RXM) {
      const auto id = static_cast<tobas::ublox::UbxRxmId>(gnss.latestId());
      const auto* payload = gnss.payload();
      if (id == tobas::ublox::UbxRxmId::COR) {
        constexpr size_t kPayloadSize = 12;
        constexpr int kPayloadVersion = 1;
        if (gnss.payloadSize() != kPayloadSize || payload[0] != kPayloadVersion) {
          std::cerr << "Unexpected UBX-RXM-COR payload size or version.\n";
          continue;
        }
        rxm_cor.decode(payload);
        std::cout << "[UBX-RXM-COR]\n";
        std::cout << rxm_cor << '\n';
      }
      else if (id == tobas::ublox::UbxRxmId::RTCM) {
        constexpr size_t kPayloadSize = 8;
        constexpr int kPayloadVersion = 2;
        if (gnss.payloadSize() != kPayloadSize || payload[0] != kPayloadVersion) {
          std::cerr << "Unexpected UBX-RXM-RTCM payload size or version.\n";
          continue;
        }
        rxm_rtcm.decode(payload);
        std::cout << "[UBX-RXM-RTCM]\n";
        std::cout << rxm_rtcm << '\n';
      }
      continue;
    }
  }
}
