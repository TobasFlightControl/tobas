// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_flight_log_gui/log_viewer/plots/vtol_controller_feedback_plot.hpp"

#include <QGridLayout>

#include <tobas_ros2_tools/time.hpp>

#include <tobas_std_tools/universal_constants.hpp>

namespace tobas::gui::log
{
namespace
{
constexpr double kMinLinearScale = 1.0;  // [m/s]
constexpr double kMinThrustScale = 1.0;  // [N]
constexpr double kMinAngleScale = 4.0;   // [deg]
}  // namespace

VtolControllerFeedbackPlotWidget::VtolControllerFeedbackPlotWidget()
  : cur_vel_x_curve_("Current Global Velocity Vx [m/s]")
  , tar_vel_x_curve_("Target Global Velocity Vx [m/s]")
  , cur_vel_z_curve_("Current Global Velocity Vz [m/s]")
  , tar_vel_z_curve_("Target Global Velocity Vz [m/s]")
  , tar_thrust_x_curve_("Target Thrust X [N]")
  , tar_thrust_z_curve_("Target Thrust Z [N]")
  , cur_alpha_curve_("Current Angle of Attack [deg]")
  , cur_beta_curve_("Current Sideslip Angle [deg]")
  , tar_beta_curve_("Target Sideslip Angle [deg]")
  , cur_beta_dot_curve_("Current Sideslip Rate [deg/s]")
  , tar_beta_dot_curve_("Target Sideslip Rate [deg/s]")
{
  const auto grid = new QGridLayout(this);

  for (size_t i = 0; i < kNumAxes; ++i) {
    plots_[i] = new QwtPlot2();
    plots_[i]->setAxisNoLabel(QwtPlot::xBottom);
    grid->addWidget(plots_[i], i % 3, i / 3, 1, 1);
  }
  // plot (0, 0)
  cur_vel_x_curve_.setPen(kCurrentValueColor, kLineWidth);
  cur_vel_x_curve_.attach(plots_[0]);
  tar_vel_x_curve_.setPen(kTargetValueColor, kLineWidth);
  tar_vel_x_curve_.attach(plots_[0]);

  // plot (1, 0)
  cur_vel_z_curve_.setPen(kCurrentValueColor, kLineWidth);
  cur_vel_z_curve_.attach(plots_[1]);
  tar_vel_z_curve_.setPen(kTargetValueColor, kLineWidth);
  tar_vel_z_curve_.attach(plots_[1]);

  // plot (2, 0)
  tar_thrust_x_curve_.setPen(kColorXYZ[0], kLineWidth);
  tar_thrust_x_curve_.attach(plots_[2]);
  tar_thrust_z_curve_.setPen(kColorXYZ[2], kLineWidth);
  tar_thrust_z_curve_.attach(plots_[2]);

  // plot (0, 1)
  cur_alpha_curve_.setPen(kCurrentValueColor, kLineWidth);
  cur_alpha_curve_.attach(plots_[3]);

  // plot (1, 1)
  cur_beta_curve_.setPen(kCurrentValueColor, kLineWidth);
  cur_beta_curve_.attach(plots_[4]);
  tar_beta_curve_.setPen(kTargetValueColor, kLineWidth);
  tar_beta_curve_.attach(plots_[4]);

  // plot (2, 1)
  cur_beta_dot_curve_.setPen(kCurrentValueColor, kLineWidth);
  cur_beta_dot_curve_.attach(plots_[5]);
  tar_beta_dot_curve_.setPen(kTargetValueColor, kLineWidth);
  tar_beta_dot_curve_.attach(plots_[5]);
}

void VtolControllerFeedbackPlotWidget::clear()
{
  for (size_t i = 0; i < kNumCurves; ++i) {
    curves_[i]->clear();
  }
  for (size_t i = 0; i < kNumAxes; ++i) {
    plots_[i]->replot();
  }
}

void VtolControllerFeedbackPlotWidget::setTimeScale(double _t_start, double _t_stop)
{
  for (auto& plot : plots_) {
    plot->setAxisScale(QwtPlot::xBottom, _t_start, _t_stop);
  }
}

void VtolControllerFeedbackPlotWidget::setData(
  const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
  const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs)
{
  plotVelXCurves(_vtol_feedback_msgs, _setpoint_msgs);
  plotVelZCurves(_vtol_feedback_msgs, _setpoint_msgs);
  plotThrustsCurves(_vtol_feedback_msgs);
  plotAlphaCurve(_vtol_feedback_msgs);
  plotBetaCurves(_vtol_feedback_msgs, _setpoint_msgs);
  plotBetaDotCurves(_vtol_feedback_msgs, _setpoint_msgs);
}

void VtolControllerFeedbackPlotWidget::plotVelXCurves(
  const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
  const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs)
{
  QVector<double> cur_vel_x_t_data;
  QVector<double> cur_vel_x_data;
  VerticalScaleRange cur_vel_x_range;

  QVector<double> tar_vel_x_t_data;
  QVector<double> tar_vel_x_data;
  VerticalScaleRange tar_vel_x_range;

  for (const auto& vtol_feedback : _vtol_feedback_msgs) {
    cur_vel_x_t_data.push_back(ros2::seconds(vtol_feedback.header.stamp));
    cur_vel_x_data.push_back(vtol_feedback.vel_x);
    cur_vel_x_range.include(cur_vel_x_data.back());
  }
  cur_vel_x_curve_.setSamples(cur_vel_x_t_data, cur_vel_x_data);

  for (const auto& setpoint_msg : _setpoint_msgs) {
    tar_vel_x_t_data.push_back(ros2::seconds(setpoint_msg.header.stamp));
    tar_vel_x_data.push_back(setpoint_msg.vel_x);
    tar_vel_x_range.include(tar_vel_x_data.back());
  }
  tar_vel_x_curve_.setSamples(tar_vel_x_t_data, tar_vel_x_data);

  // set range
  auto plot = plots_[0];
  setTargetCenteredVerticalScale(*plot, cur_vel_x_range, tar_vel_x_range, kMinLinearScale);
  plot->replot();
}

void VtolControllerFeedbackPlotWidget::plotVelZCurves(
  const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
  const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs)
{
  QVector<double> cur_vel_z_t_data;
  QVector<double> cur_vel_z_data;
  VerticalScaleRange cur_vel_z_range;

  QVector<double> tar_vel_z_t_data;
  QVector<double> tar_vel_z_data;
  VerticalScaleRange tar_vel_z_range;

  for (const auto& vtol_feedback : _vtol_feedback_msgs) {
    cur_vel_z_t_data.push_back(ros2::seconds(vtol_feedback.header.stamp));
    cur_vel_z_data.push_back(vtol_feedback.vel_z);
    cur_vel_z_range.include(cur_vel_z_data.back());
  }
  cur_vel_z_curve_.setSamples(cur_vel_z_t_data, cur_vel_z_data);

  for (const auto& setpoint_msg : _setpoint_msgs) {
    tar_vel_z_t_data.push_back(ros2::seconds(setpoint_msg.header.stamp));
    tar_vel_z_data.push_back(setpoint_msg.vel_z);
    tar_vel_z_range.include(tar_vel_z_data.back());
  }
  tar_vel_z_curve_.setSamples(tar_vel_z_t_data, tar_vel_z_data);

  // set range
  auto plot = plots_[1];
  setTargetCenteredVerticalScale(*plot, cur_vel_z_range, tar_vel_z_range, kMinLinearScale);
  plot->replot();
}

void VtolControllerFeedbackPlotWidget::plotThrustsCurves(
  const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs)
{
  QVector<double> t_data;
  QVector<double> thrust_x_data;
  QVector<double> thrust_z_data;
  VerticalScaleRange range;

  for (const auto& vtol_feedback : _vtol_feedback_msgs) {
    t_data.push_back(ros2::seconds(vtol_feedback.header.stamp));
    thrust_x_data.push_back(vtol_feedback.thrust * std::sin(vtol_feedback.thrust_angle));
    thrust_z_data.push_back(vtol_feedback.thrust * std::cos(vtol_feedback.thrust_angle));
    range.include(thrust_x_data.back());
    range.include(thrust_z_data.back());
  }
  tar_thrust_x_curve_.setSamples(t_data, thrust_x_data);
  tar_thrust_z_curve_.setSamples(t_data, thrust_z_data);

  // set range
  auto plot = plots_[2];
  setVerticalScale(*plot, range, kMinThrustScale);
  plot->replot();
}

void VtolControllerFeedbackPlotWidget::plotAlphaCurve(
  const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs)
{
  QVector<double> t_data;
  QVector<double> alpha_data;
  VerticalScaleRange range;

  for (const auto& vtol_feedback : _vtol_feedback_msgs) {
    t_data.push_back(ros2::seconds(vtol_feedback.header.stamp));
    alpha_data.push_back(vtol_feedback.alpha * st::kRad2Deg);
    range.include(alpha_data.back());
  }
  cur_alpha_curve_.setSamples(t_data, alpha_data);

  // set range
  auto plot = plots_[3];
  setVerticalScale(*plot, range, kMinAngleScale);
  plot->replot();
}

void VtolControllerFeedbackPlotWidget::plotBetaCurves(
  const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
  const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs)
{
  QVector<double> cur_beta_t_data;
  QVector<double> cur_beta_data;
  VerticalScaleRange cur_beta_range;

  QVector<double> tar_beta_t_data;
  QVector<double> tar_beta_data;
  VerticalScaleRange tar_beta_range;

  for (const auto& vtol_feedback : _vtol_feedback_msgs) {
    cur_beta_t_data.push_back(ros2::seconds(vtol_feedback.header.stamp));
    cur_beta_data.push_back(vtol_feedback.beta * st::kRad2Deg);
    cur_beta_range.include(cur_beta_data.back());
  }
  cur_beta_curve_.setSamples(cur_beta_t_data, cur_beta_data);

  for (const auto& setpoint_msg : _setpoint_msgs) {
    tar_beta_t_data.push_back(ros2::seconds(setpoint_msg.header.stamp));
    tar_beta_data.push_back(setpoint_msg.beta * st::kRad2Deg);
    tar_beta_range.include(tar_beta_data.back());
  }
  tar_beta_curve_.setSamples(tar_beta_t_data, tar_beta_data);

  // set range
  auto plot = plots_[4];
  setTargetCenteredVerticalScale(*plot, cur_beta_range, tar_beta_range, kMinAngleScale);
  plot->replot();
}

void VtolControllerFeedbackPlotWidget::plotBetaDotCurves(
  const QVector<tobas_debug_msgs::msg::VtolControllerFeedback>& _vtol_feedback_msgs,
  const QVector<tobas_msgs::msg::FixedWingSetpoint>& _setpoint_msgs)
{
  QVector<double> cur_beta_dot_t_data;
  QVector<double> cur_beta_dot_data;
  VerticalScaleRange cur_beta_dot_range;

  QVector<double> tar_beta_dot_t_data;
  QVector<double> tar_beta_dot_data;
  VerticalScaleRange tar_beta_dot_range;

  for (const auto& vtol_feedback : _vtol_feedback_msgs) {
    cur_beta_dot_t_data.push_back(ros2::seconds(vtol_feedback.header.stamp));
    cur_beta_dot_data.push_back(vtol_feedback.beta_dot * st::kRad2Deg);
    cur_beta_dot_range.include(cur_beta_dot_data.back());
  }
  cur_beta_dot_curve_.setSamples(cur_beta_dot_t_data, cur_beta_dot_data);

  for (const auto& setpoint_msg : _setpoint_msgs) {
    tar_beta_dot_t_data.push_back(ros2::seconds(setpoint_msg.header.stamp));
    tar_beta_dot_data.push_back(setpoint_msg.beta_dot * st::kRad2Deg);
    tar_beta_dot_range.include(tar_beta_dot_data.back());
  }
  tar_beta_dot_curve_.setSamples(tar_beta_dot_t_data, tar_beta_dot_data);

  // set range
  auto plot = plots_[5];
  setTargetCenteredVerticalScale(*plot, cur_beta_dot_range, tar_beta_dot_range, kMinAngleScale);
  plot->replot();
}
}  // namespace tobas::gui::log
