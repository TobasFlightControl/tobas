// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#include "tobas_simulation_gui/simulation.hpp"

#include <utility>

#include <QDebug>
#include <QHBoxLayout>
#include <QProcessEnvironment>
#include <QStringList>
#include <QVBoxLayout>

#include <tobas_constants/path.hpp>
#include <tobas_constants/ros.hpp>
#include <tobas_gui_common/constants.hpp>
#include <tobas_gui_common/local_project_builder.hpp>
#include <tobas_qt_tools/cast.hpp>
#include <tobas_qt_tools/message.hpp>
#include <tobas_qt_tools/path.hpp>
#include <tobas_qt_tools/string.hpp>
#include <tobas_qt_tools/util.hpp>
#include <tobas_qt_tools/widgets/progress_dialog.hpp>
#include <tobas_std_tools/check.hpp>

#include "tobas_simulation_gui/gazebo.hpp"

namespace tobas::gui::sim
{
SimulationWidget::SimulationWidget(const rqt::RosQtBridge& _bridge) : spinner_(Qt::WindowModal, this)
{
  start_stop_button_ = new qt::ToggleButton("Start", "Terminate");
  start_stop_button_->setFixedSize(120, 40);

  sim_settings_ = new SimulationSettingsWidget();
  dynamic_config_ = new DynamicConfigWidget();
  commanders_ = new CommandersWidget(_bridge, tree_, drone_);

  // Layout
  const auto config_rows = new QVBoxLayout();
  config_rows->addWidget(sim_settings_);
  qt::addWidgetCenter(start_stop_button_, config_rows);

  const auto cols = new QHBoxLayout(this);
  cols->setContentsMargins(0, 0, 0, 0);
  cols->addLayout(config_rows, 1);
  cols->addWidget(dynamic_config_, 1);
  cols->addWidget(commanders_, 1);

  // Connection
  connect(start_stop_button_, &qt::ToggleButton::checked, this, &self::onStartRequested);
  connect(start_stop_button_, &qt::ToggleButton::unchecked, this, &self::onTerminateRequested);

  reset();
}

SimulationWidget::~SimulationWidget()
{
  if (launch_proc_) {
    qWarning() << "Forcibly shutting down the simulation.";
    launch_proc_->blockSignals(true);
    terminateSimulation();
  }
}

void SimulationWidget::reset()
{
  TOBAS_CHECK(!launch_proc_);
  TOBAS_CHECK(state_ == kIdle);

  dynamic_config_->reset();
  commanders_->reset();

  spinner_.stop();
  start_stop_button_->setChecked(false);
  start_stop_button_->setEnabled(project_loaded_);

  sim_settings_->setEnabled(project_loaded_);
  dynamic_config_->setEnabled(false);
  commanders_->setEnabled(false);
}

void SimulationWidget::setProjectPath(const QString& _proj_path)
{
  // Update project path.
  proj_paths_.setProjPath(_proj_path);

  // Load UADF.
  const auto uadf_path = proj_paths_.originalUadfPath();
  const auto uadf = uadf_parser_.parseFromPath(uadf_path.toStdString());
  uadf_ = std::move(*uadf);

  // Load KDL tree.
  const auto tree = tree_parser_.parseFromUrdf(*uadf_.urdf);
  tree_ = std::move(*tree);

  // Load drone configuration.
  const auto tbsdrn_path = proj_paths_.tbsdrnPath();
  TOBAS_CHECK(drone_.load(tbsdrn_path.toStdString()));

  commanders_->updateInternalDataStructures();

  project_loaded_ = true;
  reset();
}

void SimulationWidget::initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns)
{
  dynamic_config_->initializeRosInterfaces(_node, _ns);
  dynamic_config_->setEnabled(true);

  commanders_->initializeRosInterfaces(_node, _ns);
  commanders_->setEnabled(true);
}

void SimulationWidget::clearRosInterfaces()
{
  dynamic_config_->clearRosInterfaces();
  dynamic_config_->setEnabled(false);

  commanders_->clearRosInterfaces();
  commanders_->setEnabled(false);
}

bool SimulationWidget::isRunning() const
{
  return state_ != kIdle;
}

std::map<QString, QString> SimulationWidget::makeGazeboLaunchArguments() const
{
  std::map<QString, QString> args{
    { "user_debug", qt::boolToText(sim_settings_->userDebug()) },
    { "mass_scale_factor", QString::number(sim_settings_->massScaleFactor()) },
    { "thrust_scale_factor", QString::number(sim_settings_->thrustScaleFactor()) },
    { "id", "id" + QString::number(kDroneId) },
    { "x", QString::number(sim_settings_->x()) },
    { "y", QString::number(sim_settings_->y()) },
    { "z", QString::number(sim_settings_->z()) },
    { "roll", QString::number(sim_settings_->roll()) },
    { "pitch", QString::number(sim_settings_->pitch()) },
    { "yaw", QString::number(sim_settings_->yaw()) },
  };

  if (const auto world_path = sim_settings_->worldPath()) {
    args["world_path"] = *world_path;
  }

  if (const auto sbus_device = sim_settings_->sbusDevicePath()) {
    args["sbus_device"] = *sbus_device;
  }

  return args;
}

void SimulationWidget::launchSimulation()
{
  TOBAS_CHECK(!launch_proc_);
  TOBAS_CHECK(state_ == kIdle);

  // Source the freshly built workspace only in the simulation process.
  // Pass paths and launch arguments as positional parameters so the shell never interprets them as commands.
  const auto setup_path = qt::expandUser(kColconWSPathHome) + "/install/local_setup.bash";
  QStringList command = { "-c",
                          R"(source "$1" && shift && exec ros2 "$@")",
                          "bash",
                          setup_path,
                          "launch",
                          proj_paths_.cfgPkgName(),
                          "gazebo.launch.xml" };

  const auto args = makeGazeboLaunchArguments();
  for (const auto& [arg_name, arg_value] : args) {
    command.append(arg_name + ":=" + arg_value);
  }

  launch_proc_ = new SimulationProcess(this);

  // Use the vehicle domain and prevent Gazebo from inheriting the last FC's interface and peer address.
  auto environment = QProcessEnvironment::systemEnvironment();
  environment.insert("ROS_DOMAIN_ID", QString::number(comm::kDomainId));
  environment.remove("ROS_STATIC_PEERS");
  environment.remove("CYCLONEDDS_URI");
  launch_proc_->setProcessEnvironment(environment);

  // Forward child process output to the caller.
  launch_proc_->setProcessChannelMode(QProcess::ForwardedChannels);

  // Handle launch process completion and errors.
  connect(launch_proc_, qOverload<int, QProcess::ExitStatus>(&QProcess::finished), this, &self::onLaunchProcessFinished);
  connect(launch_proc_, &QProcess::errorOccurred, this, &self::onLaunchProcessErrorOccurred);

  // Bash sources the workspace, then exec replaces Bash with ros2 launch so QProcess tracks the launcher directly.
  launch_proc_->start("/bin/bash", command);

  state_ = kStarting;

  qInfo().nospace() << "Simulation has been started with PID " << launch_proc_->processId() << ".";
}

void SimulationWidget::terminateLaunchProcess()
{
  TOBAS_CHECK(launch_proc_);
  TOBAS_CHECK(launch_proc_->state() != QProcess::NotRunning);

  launch_proc_->requestStop();
}

void SimulationWidget::terminateSimulation()
{
  TOBAS_CHECK(launch_proc_);
  TOBAS_CHECK(state_ != kIdle);

  if (state_ == kStopping) {
    qInfo() << "A simulation termination request has already been issued.";
    return;
  }

  state_ = kStopping;
  terminateLaunchProcess();
}

void SimulationWidget::finalizeLaunchProcess(QProcess* _process, int _code, QProcess::ExitStatus _status)
{
  TOBAS_CHECK(_process == launch_proc_);

  spinner_.stop();

  const bool expected = (state_ == kStopping);
  const auto error_string = _process->errorString();
  const auto std_out = QString::fromLocal8Bit(_process->readAllStandardOutput());
  const auto std_err = QString::fromLocal8Bit(_process->readAllStandardError());

  // Clear the guarded pointer before resetting the widget to prevent duplicate termination requests.
  _process->deleteLater();
  launch_proc_ = nullptr;
  state_ = kIdle;

  clearRosInterfaces();
  reset();

  Q_EMIT terminated();

  if (expected) {
    qt::qInfoBox(this, "The simulation has been terminated successfully.");
  }
  else {
    const auto out_msg = std_out + "\n\n" + std_err;
    const auto log_path = qt::writeTimestampedFile(out_msg + '\n', qt::expandUser(kGuiLogDir), "", "simulation_crash");

    QString error_msg = "Simulation process was terminated unexpectedly";
    if (_status == QProcess::CrashExit) {
      error_msg += ":\n\n" + error_string;
    }
    else {
      error_msg += " with exit code " + QString::number(_code) + ".";
    }
    if (log_path) {
      error_msg += "\n\nThe output has been saved to:\n" + *log_path;
    }
    else if (!out_msg.trimmed().isEmpty()) {
      error_msg += "\n\n" + out_msg;
    }

    qt::qErrorBox(this, error_msg);
  }
}

void SimulationWidget::onStartRequested()
{
  qDebug() << "SimulationWidget::onStartRequested";

  // Create a progress bar.
  qt::ProgressDialog progress("Start Simulation", 3, this);
  progress.setCancelButton(nullptr);
  progress.show();

  // Build Tobas packages.
  progress.setLabelText("Building the Tobas project packages.");
  const auto build_res = cmn::buildLocalProject(proj_paths_.getProjPath());
  if (!build_res) {
    progress.close();
    const auto& error_msg = build_res.error();
    if (error_msg.size() < cmn::kSaveLogTextSizeThresh) {
      qt::qErrorBox(this, "Failed to build the Tobas project:\n\n" + error_msg);
    }
    else {
      const auto log_path =
        qt::writeTimestampedFile(error_msg + '\n', qt::expandUser(kGuiLogDir), "", "builderr_project_local");
      if (log_path) {
        qt::qErrorBox(this, "Failed to build the Tobas project. The output has been saved to:\n" + *log_path);
      }
      else {
        qt::qErrorBox(this, "Failed to build the Tobas project, and also failed to save the error message.");
      }
    }
    reset();
    return;
  }
  progress.progressStep();

  // Launch Gazebo and wait for the server to start.
  progress.setLabelText("Launching the simulation.");
  launchSimulation();
  if (!waitUntilGazeboServerReady()) {
    progress.close();
    qt::qErrorBox(this, "Failed to start the Gazebo server.");
    reset();
    return;
  }
  progress.progressStep();

  // Wait for Gazebo rendering to start.
  progress.setLabelText("Waiting for Gazebo rendering to start.");
  if (!waitUntilGazeboRenderingReady()) {
    progress.close();
    qt::qErrorBox(this, "Failed to get the Gazebo rendering information.");
    reset();
    return;
  }
  progress.progressStep();

  // Close the progress bar.
  progress.close();

  sim_settings_->setEnabled(false);
  state_ = kRunning;
  Q_EMIT started();

  qt::qInfoBox(this, "The simulation has started successfully.");
}

void SimulationWidget::onTerminateRequested()
{
  qDebug() << "SimulationWidget::onTerminateRequested";

  TOBAS_CHECK(state_ == kRunning);

  Q_EMIT telemetryLossExpected();
  terminateSimulation();
  TOBAS_CHECK(state_ == kStopping);

  qInfo() << "Waiting for the simulation process to shutdown.";
  spinner_.start();
}

void SimulationWidget::onLaunchProcessFinished(int _code, QProcess::ExitStatus _status)
{
  qDebug().nospace() << "SimulationWidget::onLaunchProcessFinished(" << _code << ", " << _status << ")";

  const auto process = qt::qPointerCast<QProcess>(sender());
  finalizeLaunchProcess(process, _code, _status);
}

void SimulationWidget::onLaunchProcessErrorOccurred(QProcess::ProcessError _error)
{
  qDebug().nospace() << "SimulationWidget::onLaunchProcessErrorOccurred(" << _error << ")";

  if (_error != QProcess::FailedToStart) {
    return;
  }

  const auto process = qt::qPointerCast<QProcess>(sender());
  finalizeLaunchProcess(process, -1, QProcess::CrashExit);
}
}  // namespace tobas::gui::sim
