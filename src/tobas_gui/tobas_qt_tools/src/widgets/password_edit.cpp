// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_qt_tools/widgets/password_edit.hpp"

#include <QAction>

#include "tobas_qt_tools/path.hpp"

namespace tobas::qt
{
PasswordEdit::PasswordEdit(const QString& _field_name, QWidget* _parent) : super(_parent), field_name_(_field_name)
{
  const auto rsrc_path = getResourcePath();
  eye_on_ = QIcon(rsrc_path + "/eye_on.png");
  eye_off_ = QIcon(rsrc_path + "/eye_off.png");

  toggle_ = addAction(eye_off_, QLineEdit::TrailingPosition);
  toggle_->setCheckable(true);

  hideText();

  connect(toggle_, &QAction::triggered, this, &self::onToggleTriggered);
}

void PasswordEdit::showText()
{
  setMode(true);
}

void PasswordEdit::hideText()
{
  setMode(false);
}

void PasswordEdit::reset()
{
  clear();
  hideText();
}

void PasswordEdit::setMode(bool _on)
{
  setEchoMode(_on ? QLineEdit::Normal : QLineEdit::Password);
  toggle_->setChecked(_on);
  toggle_->setIcon(_on ? eye_on_ : eye_off_);
  toggle_->setToolTip((_on ? QStringLiteral("Hide %1") : QStringLiteral("Show %1")).arg(field_name_));
}

void PasswordEdit::onToggleTriggered(bool _on)
{
  const auto cursor_pos = cursorPosition();  // Keep the cursor position.
  setMode(_on);
  setCursorPosition(cursor_pos);
}
}  // namespace tobas::qt
