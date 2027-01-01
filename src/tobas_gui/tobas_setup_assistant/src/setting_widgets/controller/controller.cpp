// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_setup_assistant/setting_tabs/controller/controller.hpp"

#include <QString>
#include <QVBoxLayout>
#include <magic_enum/magic_enum.hpp>

#include <tobas_qt_tools/cast.hpp>
#include <tobas_std_tools/check.hpp>
#include <tobas_yaml_tools/convert/qstring.hpp>

#include "tobas_setup_assistant/setting_tabs/controller/custom.hpp"
#include "tobas_setup_assistant/setting_tabs/controller/fixed_wing.hpp"
#include "tobas_setup_assistant/setting_tabs/controller/non_planar_multicopter.hpp"
#include "tobas_setup_assistant/setting_tabs/controller/planar_multicopter.hpp"
#include "tobas_setup_assistant/setting_tabs/controller/random_axis_tilt_multicopter.hpp"
#include "tobas_setup_assistant/setting_tabs/controller/y_axis_tilt_multicopter.hpp"
#include "tobas_setup_assistant/setting_tabs/controller/y_axis_tilt_vtol.hpp"

namespace tobas::gui::sa::ctrl
{
ControllerWidget::ControllerWidget()
{
  dont_use_builtin_ctrl_ = new QCheckBox("Do not use the built-in controller");
  dont_use_builtin_ctrl_->setToolTip(
    "Use your own controller implementation and select the command type it expects in each flight mode.");

  stack_ = new qt::StackedWidget();

  addController(new CustomFrameWidget());
  addController(new PlanarMulticopterWidget());
  addController(new NonPlanarMulticopterWidget());
  addController(new YAxisTiltMulticopterWidget());
  addController(new RandomAxisTiltMulticopterWidget());
  addController(new FixedWingWidget());
  addController(new YAxisTiltVtolWidget());
  TOBAS_CHECK(static_cast<size_t>(stack_->count()) == magic_enum::enum_count<FrameType>());

  // Layout
  const auto rows = new QVBoxLayout(this);
  rows->addWidget(stack_);
  rows->addStretch(1);
  rows->addWidget(dont_use_builtin_ctrl_);

  // Connection
  connect(dont_use_builtin_ctrl_, &QCheckBox::toggled, this, &self::onDontUseBuiltinCtrlCheckBoxToggled);
}

const char* ControllerWidget::name() const
{
  return "Flight Controller";
}

const char* ControllerWidget::title() const
{
  return "Configure Flight Controller";
}

const char* ControllerWidget::description() const
{
  return "Configure the controller for the airframe type detected from the UADF. "
         "Adjust the available controller options, or disable the built-in controller "
         "and configure the RC command type for each flight mode "
         "when using your own controller.";
}

void ControllerWidget::updateInternalDataStructures()
{
}

void ControllerWidget::setToDefaults()
{
  for (int i = 0; i < stack_->count(); ++i) {
    widget(i)->setToDefaults();
  }

  setFrameType(frame_type_);
}

bool ControllerWidget::isValid()
{
  if (!selected()->isValid()) {
    return false;
  }

  return true;
}

YAML::Node ControllerWidget::dump() const
{
  YAML::Node node(YAML::NodeType::Map);

  node[dont_use_builtin_ctrl_->text()] = dont_use_builtin_ctrl_->isChecked();

  for (int i = 0; i < stack_->count(); ++i) {
    const auto controller = widget(i);
    node[textFromEnum(controller->frameType())] = controller->dump();
  }

  return node;
}

void ControllerWidget::load(const YAML::Node& _node)
{
  dont_use_builtin_ctrl_->setChecked(_node[dont_use_builtin_ctrl_->text()].as<bool>());

  for (int i = 0; i < stack_->count(); ++i) {
    const auto controller = widget(i);
    controller->load(_node[textFromEnum(controller->frameType())]);
  }
}

void ControllerWidget::setFrameType(FrameType _type)
{
  frame_type_ = _type;

  // Built-in controllers cannot be used if the frame type is undefined.
  if (_type == FrameType::kUndefined) {
    dont_use_builtin_ctrl_->setChecked(true);
    dont_use_builtin_ctrl_->setEnabled(false);
  }
  else {
    dont_use_builtin_ctrl_->setChecked(false);
    dont_use_builtin_ctrl_->setEnabled(true);
  }

  showCtrlWidgetWithFrameType(_type);
}

bool ControllerWidget::useBuiltinContrller() const
{
  return !dont_use_builtin_ctrl_->isChecked();
}

QString ControllerWidget::controllerPackage() const
{
  return selected()->controllerPackage();
}

QString ControllerWidget::pluginName() const
{
  return selected()->pluginName();
}

RcCommand ControllerWidget::acrobatModeCommand() const
{
  return selected()->acrobatModeCommand();
}

RcCommand ControllerWidget::stabilizeModeCommand() const
{
  return selected()->stabilizeModeCommand();
}

RcCommand ControllerWidget::loiterModeCommand() const
{
  return selected()->loiterModeCommand();
}

YAML::Node ControllerWidget::staticParams() const
{
  return selected()->staticParams();
}

void ControllerWidget::addController(BaseControllerWidget* _widget)
{
  _widget->layout()->setContentsMargins(0, 0, 0, 0);
  stack_->addWidget(_widget);
}

BaseControllerWidget* ControllerWidget::widget(int _index)
{
  return qt::qPointerCast<BaseControllerWidget>(stack_->widget(_index));
}

const BaseControllerWidget* ControllerWidget::widget(int _index) const
{
  return qt::qConstPointerCast<BaseControllerWidget>(stack_->widget(_index));
}

BaseControllerWidget* ControllerWidget::selected()
{
  return qt::qPointerCast<BaseControllerWidget>(stack_->currentWidget());
}

const BaseControllerWidget* ControllerWidget::selected() const
{
  return qt::qConstPointerCast<BaseControllerWidget>(stack_->currentWidget());
}

void ControllerWidget::showCtrlWidgetWithFrameType(FrameType _type)
{
  for (int i = 0; i < stack_->count(); ++i) {
    if (widget(i)->frameType() == _type) {
      stack_->setCurrentIndex(i);
      return;
    }
  }

  throw std::runtime_error("Controller widget not found for frame type: " + textFromEnum(_type).toStdString());
}

void ControllerWidget::onDontUseBuiltinCtrlCheckBoxToggled(bool _checked)
{
  if (_checked) {
    showCtrlWidgetWithFrameType(FrameType::kUndefined);
  }
  else {
    showCtrlWidgetWithFrameType(frame_type_);
  }
}
}  // namespace tobas::gui::sa::ctrl
