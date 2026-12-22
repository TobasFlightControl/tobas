// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_setup_assistant/setting_tabs/hardware/fc3xx.hpp"

#include <tobas_std_tools/universal_constants.hpp>

namespace tobas::gui::sa::hw
{
FC3xxWidget::FC3xxWidget()
{
}

const char* FC3xxWidget::name() const
{
  return "Tobas FC3xx";
}

YAML::Node FC3xxWidget::dump() const
{
  return YAML::Node(YAML::NodeType::Map);
}

void FC3xxWidget::load(const YAML::Node&)
{
}

void FC3xxWidget::setToDefaults()
{
}

bool FC3xxWidget::isValid()
{
  return true;
}

const char* FC3xxWidget::hardwarePackage() const
{
  return "tobas_fc3xx_ros";
}

double FC3xxWidget::gyroNoiseDensity() const
{
  return 0.011 * st::kDeg2Rad;  // ISM330DLC
}

double FC3xxWidget::gyroRandomWalk() const
{
  return 0.0;  // TODO
}

int FC3xxWidget::gyroBiasCorrTime() const
{
  return 1000;  // TODO
}

double FC3xxWidget::accNoiseDensity() const
{
  return 1.7e-4 * st::kGravity;  // ISM330DLC
}

double FC3xxWidget::accRandomWalk() const
{
  return 0.0;  // TODO
}

int FC3xxWidget::accBiasCorrTime() const
{
  return 300;  // TODO
}

int FC3xxWidget::magUpdateRate() const
{
  return 100;  // IIS2MDCDriverNode samples every 10 ms.
}

double FC3xxWidget::magNoiseStddev() const
{
  return 4.6e-3;  // IIS2MDC
}

double FC3xxWidget::magHardBiasNorm() const
{
  return 0.03;  // The IIS2MDC maximum is 6000 nT, but set this lower assuming calibration.
}

int FC3xxWidget::presUpdateRate() const
{
  return 50;
}

double FC3xxWidget::presNoiseStddev() const
{
  return 1.16;  // ILPS22QS (Table 23: FS = 1260, AVG = 32, ODR/4)
}

int FC3xxWidget::gnssUpdateRate() const
{
  return 20;  // Simulate a ZED-F9P. The hardware driver selects the rate by receiver model.
}

double FC3xxWidget::gnssHorizontalPositionAccuracy() const
{
  return 5.0;  // Typical standalone positioning accuracy.
}

double FC3xxWidget::gnssVerticalPositionAccuracy() const
{
  return 10.0;  // Typical standalone positioning accuracy.
}

double FC3xxWidget::gnssHorizontalVelocityStddev() const
{
  return 0.05;  // FIXME: Accuracy and standard deviation are different.
}

double FC3xxWidget::gnssVerticalVelocityStddev() const
{
  return 0.05;  // FIXME: Accuracy and standard deviation are different.
}

int FC3xxWidget::numPwmChannels() const
{
  return 8;
}

int FC3xxWidget::numDShotChannels() const
{
  return 8;
}

bool FC3xxWidget::hasRpmFilter() const
{
  return true;
}
}  // namespace tobas::gui::sa::hw
