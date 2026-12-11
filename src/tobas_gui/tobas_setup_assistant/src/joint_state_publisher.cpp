// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_setup_assistant/joint_state_publisher.hpp"

#include <algorithm>
#include <cmath>
#include <functional>

#include <QDebug>
#include <QHBoxLayout>
#include <QVBoxLayout>

#include <tobas_math/definitions.hpp>
#include <tobas_qt_tools/util.hpp>
#include <tobas_qt_tools/widgets/scroll_area.hpp>
#include <tobas_ros2_tools/qos.hpp>
#include <tobas_ros2_tools/register.hpp>
#include <tobas_std_tools/vector.hpp>

namespace tobas::gui::sa
{
JointStatePublisherWidget::JointStatePublisherWidget(
  rclcpp::Node::SharedPtr _node,
  const uadf::Model& _uadf,
  const kdl::Tree& _tree)
  : node_(_node), uadf_(_uadf), tree_(_tree), rnd_gen_(rnd_dev_())
{
  const auto content = new QWidget();
  slider_grid_ = new QGridLayout(content);
  slider_grid_->setAlignment(Qt::AlignTop);
  slider_grid_->setColumnStretch(0, 1);
  slider_grid_->setColumnStretch(1, 1);

  const auto scroll_area = new qt::ScrollArea();
  scroll_area->setSizePolicy(QSizePolicy::Preferred, QSizePolicy::Expanding);
  scroll_area->setWidget(content);

  zero_button_ = new QPushButton("Zero");
  lower_button_ = new QPushButton("Lower");
  center_button_ = new QPushButton("Center");
  upper_button_ = new QPushButton("Upper");
  random_button_ = new QPushButton("Random");

  setControlButtonsEnabled(false);

  // Layout
  const auto button_cols = new QHBoxLayout();
  button_cols->addWidget(zero_button_);
  button_cols->addWidget(lower_button_);
  button_cols->addWidget(center_button_);
  button_cols->addWidget(upper_button_);
  button_cols->addWidget(random_button_);

  const auto root_rows = new QVBoxLayout(this);
  root_rows->setContentsMargins(0, 0, 0, 0);
  root_rows->addWidget(scroll_area);
  root_rows->addLayout(button_cols);

  // Connection
  connect(zero_button_, &QPushButton::clicked, this, &self::onZeroButtonClicked);
  connect(lower_button_, &QPushButton::clicked, this, &self::onLowerButtonClicked);
  connect(center_button_, &QPushButton::clicked, this, &self::onCenterButtonClicked);
  connect(upper_button_, &QPushButton::clicked, this, &self::onUpperButtonClicked);
  connect(random_button_, &QPushButton::clicked, this, &self::onRandomButtonClicked);
  connect(&publish_timer_, &QTimer::timeout, this, &self::publishCurrentPositions);

  // Register publishers.
  js_pub_ = ros2::createPublisher<sensor_msgs::msg::JointState>(node_, "joint_states");
  drs_pub_ = ros2::createPublisher<tobas_visualization_msgs::msg::DisplayRobotState>(
    node_, "display_robot_state", ros2::qos::ReliableStreamQoS());
}

void JointStatePublisherWidget::updateInternalDataStructures()
{
  js_.name.clear();
  js_.position.clear();
  sliders_.clear();
  thrust_joints_.clear();
  qt::clearLayout(slider_grid_);

  for (const auto& [_, elem] : tree_.getSegments()) {
    const auto& joint = elem.segment.joint();
    if (joint.type == kdl::Joint::kFixed) {
      continue;
    }

    js_.name.push_back(joint.name);
    js_.position.push_back(0.0);

    const auto thrust_it = uadf_.thrusts.find(joint.name);
    if (thrust_it != uadf_.thrusts.end()) {  // Rotate `thrust` joints automatically.
      const auto rotation_sign = thrust_it->second.direction == uadf::Thrust::CCW ? 1.0 : -1.0;
      thrust_joints_.push_back({ js_.position.size() - 1, rotation_sign });

      qDebug() << QString::fromStdString(joint.name) << "will rotate automatically.";
    }
    else {  // Allow users to control other movable joints with sliders.
      const auto slider = new qt::IntSliderDisplay();
      slider->setText(QString::fromStdString(joint.name));

      const auto is_rotation = joint.type == kdl::Joint::kRotation;
      const auto position_per_step = is_rotation ? math::kDeg2Rad : 0.001;

      auto lower_limit = joint.lower_limit;
      auto upper_limit = joint.upper_limit;
      if (is_rotation && upper_limit - lower_limit > M_2PI) {
        lower_limit = -M_PI;
        upper_limit = +M_PI;
      }
      slider->setRange(std::round(lower_limit / position_per_step), std::round(upper_limit / position_per_step));
      slider->setValue(0);
      slider->setSuffix(is_rotation ? " deg" : " mm");

      connect(
        slider,
        &qt::IntSliderDisplay::valueChanged,
        this,
        std::bind(&self::onValueChanged, this, std::placeholders::_1, joint.name, position_per_step));

      const auto index = static_cast<int>(sliders_.size());
      slider_grid_->addWidget(slider, index / 2, index % 2);
      sliders_.push_back(slider);

      qDebug() << QString::fromStdString(joint.name) << "was added to the JSP slider.";
    }
  }

  // Enable the control buttons only when controllable joints exist.
  setControlButtonsEnabled(!sliders_.empty());

  // Start to publish joint states.
  constexpr int kPublishPositionsInterval = 10;  // [ms]
  publish_timer_.start(kPublishPositionsInterval);
  thrust_rotation_timer_.start();
}

void JointStatePublisherWidget::publishCurrentPositions()
{
  // Update the thrust joint positions.
  const auto elapsed_sec = static_cast<double>(thrust_rotation_timer_.restart()) / 1000.0;
  constexpr double kThrustJointAngularVelocity = M_PI / 6;  // [rad/s]
  for (const auto& thrust_joint : thrust_joints_) {
    auto& position = js_.position.at(thrust_joint.state_index);
    position = std::remainder(position + thrust_joint.rotation_sign * kThrustJointAngularVelocity * elapsed_sec, M_2PI);
  }

  js_.header.stamp = node_->now();

  auto js = make_unique<sensor_msgs::msg::JointState>(js_);
  js_pub_->publish(std::move(js));

  auto drs = std::make_unique<tobas_visualization_msgs::msg::DisplayRobotState>();
  drs->state.joint_state = js_;
  drs->state.is_diff = js_.name.empty();  // Mark empty states as diffs to avoid RViz's empty JointState error.
  drs_pub_->publish(std::move(drs));
}

void JointStatePublisherWidget::setControlButtonsEnabled(bool _enabled)
{
  zero_button_->setEnabled(_enabled);
  lower_button_->setEnabled(_enabled);
  center_button_->setEnabled(_enabled);
  upper_button_->setEnabled(_enabled);
  random_button_->setEnabled(_enabled);
}

void JointStatePublisherWidget::onValueChanged(int _value, const std::string& _jnt_name, double _position_per_step)
{
  const auto idx = st::index(js_.name, _jnt_name);
  if (idx < 0) {
    qWarning() << "Joint" << QString::fromStdString(_jnt_name) << "does not exist.";
    return;
  }

  js_.position.at(idx) = _value * _position_per_step;
}

void JointStatePublisherWidget::onZeroButtonClicked()
{
  for (auto& slider : sliders_) {
    slider->setValue(0.0);
  }
}

void JointStatePublisherWidget::onLowerButtonClicked()
{
  for (auto& slider : sliders_) {
    slider->setValue(slider->getMinimum());
  }
}

void JointStatePublisherWidget::onCenterButtonClicked()
{
  for (auto& slider : sliders_) {
    const auto value = (slider->getMinimum() + slider->getMaximum()) / 2;
    slider->setValue(value);
  }
}

void JointStatePublisherWidget::onUpperButtonClicked()
{
  for (auto& slider : sliders_) {
    slider->setValue(slider->getMaximum());
  }
}

void JointStatePublisherWidget::onRandomButtonClicked()
{
  for (auto& slider : sliders_) {
    std::uniform_int_distribution<int> uniform(slider->getMinimum(), slider->getMaximum());
    const auto value = uniform(rnd_gen_);
    slider->setValue(value);
  }
}
}  // namespace tobas::gui::sa
