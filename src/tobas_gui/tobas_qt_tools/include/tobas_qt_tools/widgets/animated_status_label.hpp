// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <QLabel>
#include <QTimer>

namespace tobas::qt
{
/** Display plain status text with optional animated trailing dots. */
class AnimatedStatusLabel : public QLabel
{
public:
  explicit AnimatedStatusLabel(QWidget* _parent = nullptr);

  void setStatus(const QString& _text, bool _animated = true);

private:
  void updateText();

  QTimer animation_timer_;
  QString status_text_;
  int dots_ = 0;
};
}  // namespace tobas::qt
