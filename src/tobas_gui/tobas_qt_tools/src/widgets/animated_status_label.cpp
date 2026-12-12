// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_qt_tools/widgets/animated_status_label.hpp"

#include <QFontMetrics>
#include <QtMath>

namespace tobas::qt
{
namespace
{
constexpr int kMaxDots = 3;
}  // namespace

AnimatedStatusLabel::AnimatedStatusLabel(QWidget* _parent) : QLabel(_parent)
{
  animation_timer_.setInterval(500);

  connect(
    &animation_timer_,
    &QTimer::timeout,
    this,
    [this]
    {
      dots_ = (dots_ + 1) % (kMaxDots + 1);
      updateText();
    });
}

void AnimatedStatusLabel::setStatus(const QString& _text, bool _animated)
{
  if (_animated && !_text.isEmpty()) {
    // Reserve space for the longest frame to keep the label steady.
    const QFontMetricsF metrics(font(), this);
    setMinimumWidth(qCeil(metrics.horizontalAdvance(_text + QString(kMaxDots, '.'))));
    if (!animation_timer_.isActive()) {
      animation_timer_.start();
    }
  }
  else {
    animation_timer_.stop();
    dots_ = 0;
    setMinimumWidth(0);
  }

  status_text_ = _text;
  updateText();
}

void AnimatedStatusLabel::updateText()
{
  setText(status_text_ + QString(dots_, '.'));
}
}  // namespace tobas::qt
