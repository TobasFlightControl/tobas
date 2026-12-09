// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <array>

#include <tobas_qwt_wrapper/qwt_plot_curve.hpp>

#include <tobas_debug_msgs/msg/y_axis_tilt_vtol_controller_feedback.hpp>

#include "./utilities/utilities.hpp"

namespace tobas::gui::log
{
class YAxisTiltVtolControllerFeedbackPlotWidget : public BasePlotWidget
{
  Q_OBJECT

  static constexpr size_t kNumAxesPerGroup = 3;
  static constexpr size_t kNumGroups = 2;
  static constexpr size_t kNumAxes = 5;

  using ValueRanges = std::array<VerticalScaleRange, kNumAxes>;

public:
  explicit YAxisTiltVtolControllerFeedbackPlotWidget();

  void clear() override;
  void setTimeScale(double _t_start, double _t_stop) override;

  void setData(const QVector<tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback>& msg);

private:
  std::array<QwtPlot2*, kNumAxes> plots_;

  std::array<qwt::QwtPlotCurveWrapper, kNumAxes> cur_curves_;
  std::array<qwt::QwtPlotCurveWrapper, kNumAxes> tar_curves_;

  ValueRanges updateCurrentSamples(const QVector<tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback>& msgs);
  ValueRanges updateTargetSamples(const QVector<tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback>& msgs);
};
}  // namespace tobas::gui::log
