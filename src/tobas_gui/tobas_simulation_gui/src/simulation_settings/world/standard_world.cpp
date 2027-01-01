// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_simulation_gui/simulation_settings/world/standard_world.hpp"

#include <filesystem>

#include <QHBoxLayout>
#include <ament_index_cpp/get_package_share_path.hpp>

namespace fs = std::filesystem;

namespace tobas::gui::sim
{
WorldWidget_Standard::WorldWidget_Standard()
{
  setToolTip("Select a bundled Gazebo world for the simulation.");

  const auto cols = new QHBoxLayout(this);

  combo_box_ = new qt::ComboBox();
  combo_box_->setSizePolicy(QSizePolicy::Expanding, QSizePolicy::Preferred);
  cols->addWidget(combo_box_);

  // Add world names.
  const auto pkg_path = ament_index_cpp::get_package_share_path("tobas_gazebo_sim");
  for (const auto& entry : fs::recursive_directory_iterator(pkg_path / "worlds")) {
    if (entry.is_regular_file() && entry.path().extension() == ".world") {
      const auto world_name = QString::fromStdString(entry.path().stem().string());
      combo_box_->addItem(world_name, QString::fromStdString(entry.path().string()));
    }
  }

  combo_box_->sort();
  combo_box_->setCurrentText("null_island");
}

std::optional<QString> WorldWidget_Standard::worldPath() const
{
  const auto world_path = combo_box_->currentData().toString();
  if (world_path.isEmpty()) {
    return std::nullopt;
  }
  return world_path;
}
}  // namespace tobas::gui::sim
