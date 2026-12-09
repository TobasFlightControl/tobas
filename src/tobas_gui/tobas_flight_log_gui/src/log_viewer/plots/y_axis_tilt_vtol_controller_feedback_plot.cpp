// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_flight_log_gui/log_viewer/plots/y_axis_tilt_vtol_controller_feedback_plot.hpp"

#include <QGridLayout>

#include <tobas_ros2_tools/time.hpp>

namespace tobas::gui::log
{
YAxisTiltVtolControllerFeedbackPlotWidget::YAxisTiltVtolControllerFeedbackPlotWidget()
  : cur_curves_{ "Current Moment X [Nm]",
                 "Current Moment Y [Nm]",
                 "Current Moment Z [Nm]",
                 "Current Force X [N]",
                 "Current Force Z [N]" }
  , tar_curves_{ "Target Moment X [Nm]",
                 "Target Moment Y [Nm]",
                 "Target Moment Z [Nm]",
                 "Target Force X [Nm]",
                 "Target Force Z [Nm]" }
{
  const auto grid = new QGridLayout(this);

  for (size_t i = 0; i < kNumAxes; ++i) {
    plots_[i] = new QwtPlot2();
    plots_[i]->setAxisNoLabel(QwtPlot::xBottom);
    grid->addWidget(plots_[i], i % 3, i / 3, 1, 1);

    cur_curves_[i].setPen(kCurrentValueColor, kLineWidth);
    cur_curves_[i].attach(plots_[i]);

    tar_curves_[i].setPen(kTargetValueColor, kLineWidth);
    tar_curves_[i].attach(plots_[i]);
  }
}

void YAxisTiltVtolControllerFeedbackPlotWidget::clear()
{
  for (size_t i = 0; i < kNumAxes; ++i) {
    cur_curves_[i].clear();
    tar_curves_[i].clear();
    plots_[i]->replot();
  }
}

void YAxisTiltVtolControllerFeedbackPlotWidget::setTimeScale(double _t_start, double _t_stop)
{
  for (auto& plot : plots_) {
    plot->setAxisScale(QwtPlot::xBottom, _t_start, _t_stop);
  }
}

void YAxisTiltVtolControllerFeedbackPlotWidget::setData(
  const QVector<tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback>& _msgs)
{
  const auto ranges = updateCurrentSamples(_msgs);
  const auto tar_ranges = updateTargetSamples(_msgs);

  constexpr double kMinMomentScale = 0.1;  // [Nm]
  constexpr double kMinForceScale = 1.0;   // [N]
  for (size_t i = 0; i < kNumAxes; ++i) {
    const auto minimum_half_range = i < kNumAxesPerGroup ? kMinMomentScale : kMinForceScale;
    setTargetCenteredVerticalScale(*plots_[i], ranges[i], tar_ranges[i], minimum_half_range);
  }

  for (auto& plot : plots_) {
    plot->replot();
  }
}

YAxisTiltVtolControllerFeedbackPlotWidget::ValueRanges YAxisTiltVtolControllerFeedbackPlotWidget::updateCurrentSamples(
  const QVector<tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback>& _msgs)
{
  QVector<double> t_data;
  std::array<QVector<double>, kNumAxes> val_data;
  ValueRanges ranges;

  for (const auto& msg : _msgs) {
    t_data.push_back(ros2::seconds(msg.header.stamp));

    val_data[0].push_back(msg.wrench.data[0]);
    val_data[1].push_back(msg.wrench.data[1]);
    val_data[2].push_back(msg.wrench.data[2]);
    val_data[3].push_back(msg.wrench.data[3]);
    val_data[4].push_back(msg.wrench.data[4]);

    for (size_t i = 0; i < kNumAxes; ++i) {
      ranges[i].include(val_data[i].back());
    }
  }

  for (size_t i = 0; i < kNumAxes; ++i) {
    cur_curves_[i].setSamples(t_data, val_data[i]);
  }

  return ranges;
}

YAxisTiltVtolControllerFeedbackPlotWidget::ValueRanges YAxisTiltVtolControllerFeedbackPlotWidget::updateTargetSamples(
  const QVector<tobas_debug_msgs::msg::YAxisTiltVtolControllerFeedback>& _msgs)
{
  QVector<double> t_data;
  std::array<QVector<double>, kNumAxes> val_data;
  ValueRanges ranges;

  for (const auto& msg : _msgs) {
    t_data.push_back(ros2::seconds(msg.header.stamp));

    val_data[0].push_back(msg.wrench_sp.data[0]);
    val_data[1].push_back(msg.wrench_sp.data[1]);
    val_data[2].push_back(msg.wrench_sp.data[2]);
    val_data[3].push_back(msg.wrench_sp.data[3]);
    val_data[4].push_back(msg.wrench_sp.data[4]);

    for (size_t i = 0; i < kNumAxes; ++i) {
      ranges[i].include(val_data[i].back());
    }
  }

  for (size_t i = 0; i < kNumAxes; ++i) {
    tar_curves_[i].setSamples(t_data, val_data[i]);
  }

  return ranges;
}
}  // namespace tobas::gui::log
