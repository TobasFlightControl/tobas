// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <array>

#include <tobas_qwt_wrapper/qwt_plot_curve.hpp>

#include <tobas_debug_msgs/msg/vtol_controller_feedback.hpp>
#include <tobas_msgs/msg/fixed_wing_setpoint.hpp>

#include "./utilities/utilities.hpp"

namespace tobas::gui::log
{
class VtolControllerFeedbackPlotWidget : public BasePlotWidget
{
  Q_OBJECT

  static constexpr size_t kNumAxesPerGroup = 3;
  static constexpr size_t kNumGroups = 2;
  static constexpr size_t kNumAxes = kNumAxesPerGroup * kNumGroups;
  static constexpr size_t kNumCurves = 11;

  using ValueRanges = std::array<VerticalScaleRange, kNumAxes>;

public:
  explicit VtolControllerFeedbackPlotWidget();

  void clear() override;
  void setTimeScale(double _t_start, double _t_stop) override;

  void setData(
    const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
    const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs);

private:
  std::array<QwtPlot2*, kNumAxes> plots_;

  qwt::QwtPlotCurveWrapper cur_vel_x_curve_;
  qwt::QwtPlotCurveWrapper tar_vel_x_curve_;
  qwt::QwtPlotCurveWrapper cur_vel_z_curve_;
  qwt::QwtPlotCurveWrapper tar_vel_z_curve_;
  qwt::QwtPlotCurveWrapper tar_thrust_x_curve_;
  qwt::QwtPlotCurveWrapper tar_thrust_z_curve_;
  qwt::QwtPlotCurveWrapper cur_alpha_curve_;
  qwt::QwtPlotCurveWrapper cur_beta_curve_;
  qwt::QwtPlotCurveWrapper tar_beta_curve_;
  qwt::QwtPlotCurveWrapper cur_beta_dot_curve_;
  qwt::QwtPlotCurveWrapper tar_beta_dot_curve_;
  std::array<qwt::QwtPlotCurveWrapper*, kNumCurves> curves_ = {
    &cur_vel_x_curve_,    &tar_vel_x_curve_,    &cur_vel_z_curve_,   &tar_vel_z_curve_,
    &tar_thrust_x_curve_, &tar_thrust_z_curve_, &cur_alpha_curve_,   &cur_beta_curve_,
    &tar_beta_curve_,     &cur_beta_dot_curve_, &tar_beta_dot_curve_
  };

  void plotVelXCurves(
    const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
    const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs);
  void plotVelZCurves(
    const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
    const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs);
  void plotThrustsCurves(const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs);
  void plotAlphaCurve(const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs);
  void plotBetaCurves(
    const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
    const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs);
  void plotBetaDotCurves(
    const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
    const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs);
  ValueRanges updateCurrentSamples(const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs);
  ValueRanges updateTargetSamples(const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs);
};
}  // namespace tobas::gui::log
