// SPDX-License-Identifier: GPL-3.0-or-later
// Copyright (C) 2026 Tobas, Inc.

#pragma once

#include <optional>

#include <QProgressBar>
#include <QPushButton>
#include <rviz_common/properties/property.hpp>

#include <tobas_eigen_tools/ellipsoid.hpp>
#include <tobas_ros2_tools/register.hpp>
#include <tobas_rqt_bridge/bridge.hpp>
#include <tobas_rqt_tools/sync_service_client.hpp>
#include <tobas_rviz_wrapper/rviz.hpp>

#include <geometry_msgs/msg/point_stamped.hpp>
#include <sensor_msgs/msg/point_cloud.hpp>
#include <tobas_real_msgs/srv/set_magnetometer_params.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "../base.hpp"
#include "./face_circle.hpp"

namespace tobas::gui::hws
{
class CompleteMagCalibWidget : public BaseMagCalibWidget
{
  Q_OBJECT

  using self = CompleteMagCalibWidget;

  static constexpr int kMaxDataSize = 10000;  ///< RViz limits the maximum to 100000.

  static constexpr size_t kTopIdx = 0;
  static constexpr size_t kBottomIdx = kTopIdx + 1;
  static constexpr size_t kFrontIdx = kBottomIdx + 1;
  static constexpr size_t kBackIdx = kFrontIdx + 1;
  static constexpr size_t kLeftIdx = kBackIdx + 1;
  static constexpr size_t kRightIdx = kLeftIdx + 1;
  static constexpr size_t kFaceSize = kRightIdx + 1;

public:
  explicit CompleteMagCalibWidget(const rqt::RosQtBridge& _bridge);

  void reset() override;
  void initializeRosInterfaces(rclcpp::Node::SharedPtr _node, const std::string& _ns, bool _simulation) override;
  void clearRosInterfaces() override;

protected:
  void paintEvent(QPaintEvent* _event) override;

private:
  rclcpp::Node::SharedPtr node_;

  std::optional<rqt::SyncServiceClientWrapper<tobas_real_msgs::srv::SetMagnetometerParams>> set_params_sc_;

  rviz::RvizFrameManager rviz_manager_;

  QPushButton* start_button_;
  QPushButton* finish_button_;
  QPushButton* cancel_button_;

  QProgressBar* progress_bar_;
  std::array<FaceCircleWidget*, kFaceSize> face_circles_;

  bool ros_initialized_ = false;
  bool simulation_ = false;
  bool running_ = false;
  int cnt_ = 0;
  builtin_interfaces::msg::Time last_time_;
  size_t last_face_idx_;
  std::array<double, kFaceSize> rot_angles_;
  std::array<bool, kFaceSize> completed_;
  std::array<kdl::Vector, kMaxDataSize> buf_;
  std::array<bool, kMaxDataSize> active_;

  // ROS messages
  tobas_msgs::MagneticField::ConstSharedPtr mag_raw_;
  tobas_msgs::msg::Arming::ConstSharedPtr arming_;
  tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr odom_;

  // ROS Pub/Sub
  ros2::PublisherPtr<geometry_msgs::msg::PointStamped> samples_pub_;
  ros2::PublisherPtr<sensor_msgs::msg::PointCloud> used_pub_;
  ros2::PublisherPtr<sensor_msgs::msg::PointCloud> removed_pub_;
  ros2::PublisherPtr<sensor_msgs::msg::PointCloud> calibrated_pub_;
  ros2::PublisherPtr<visualization_msgs::msg::MarkerArray> ellipsoid_pub_;

  void initializeRviz();

  /** Reset to the state before calibration starts. */
  void resetToPreStart();

  /** Clear the point cloud on the screen. */
  void clearDisplayPoints();

  int numActiveSamples() const;
  size_t computeFaceIndex() const;

  /** Equalize density: https://www.jstage.jst.go.jp/article/pscjspe/2011A/0/2011A_0_277/_pdf/-char/ja */
  void subsample();

  /** Remove outliers: https://www.codexa.net/python-outlier/ */
  void removeOutliers();

  /** Find the offset using sphere approximation. */
  bool
  computeHardBias(const Eigen::VectorXd& _x, const Eigen::VectorXd& _y, const Eigen::VectorXd& _z, Eigen::Vector3d& _dst);

  /** Find distortion using ellipsoid approximation. */
  bool
  computeSoftBias(const Eigen::VectorXd& _x, const Eigen::VectorXd& _y, const Eigen::VectorXd& _z, Eigen::Vector6d& _dst);

  /** Update FC parameters. */
  bool updateRemoteParameters(const Eigen::Vector3d& _hard_bias, const Eigen::Vector6d& _soft_bias);

  /** Display the result point cloud. */
  void displayPointClouds(const eigen::Ellipsoid& _ellipsoid);

  /** Display the estimated ellipsoid. */
  void displayEllipsoidWireFrame(const eigen::Ellipsoid& _ellipsoid);
  void addEllipsoidPoint(
    double _theta,
    double _phi,
    const eigen::Ellipsoid& _ellipsoid,
    std::vector<geometry_msgs::msg::Point>& _points);

private Q_SLOTS:
  void onStartButtonClicked();
  void onCancelButtonClicked();
  void onFinishButtonClicked();

  void magCb(const tobas_msgs::MagneticField::ConstSharedPtr& _msg);
  void armingCb(const tobas_msgs::msg::Arming::ConstSharedPtr& _msg);
  void odomCb(const tobas_msgs::OdometryWithCovarianceStamped::ConstSharedPtr& _msg);
};
}  // namespace tobas::gui::hws
