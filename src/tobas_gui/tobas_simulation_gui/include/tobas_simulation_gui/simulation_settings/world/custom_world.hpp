// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>

#include <QLineEdit>
#include <QPushButton>
#include <QSettings>
#include <QString>

#include "./base.hpp"

namespace tobas::gui::sim
{
class CustomWorldWidget : public BaseWorldWidget
{
  Q_OBJECT

  using self = CustomWorldWidget;

public:
  explicit CustomWorldWidget();

  std::optional<QString> worldPath() const override;

private:
  QSettings settings_store_;

  QLineEdit* file_text_;
  QPushButton* browse_button_;

private Q_SLOTS:
  void onBrowseButtonClicked();
};
}  // namespace tobas::gui::sim
