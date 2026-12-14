^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tobas_core
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.16.11 (2026-12-14)
--------------------

2.16.10 (2026-11-21)
--------------------

2.16.9 (2026-10-19)
-------------------

2.16.8 (2026-10-16)
-------------------

2.16.7 (2026-10-14)
-------------------
* change: Receive external repulsive acceleration
  Remove tobas_object_avoidance and its launch and install dependencies.
  Expose repulsive_acceleration through the remote interface while
  preserving its message type and controller settings for compatibility.
* Contributors: Masayoshi Dohi

2.16.6 (2026-10-03)
-------------------

2.16.5 (2026-09-26)
-------------------

2.16.4 (2026-09-25)
-------------------

2.16.3 (2026-09-25)
-------------------

2.16.2 (2026-09-22)
-------------------
* revert version
* update CHANGELOG.rst
* modify: Bump version to 2.16.2
* Contributors: Masayoshi Dohi

2.16.1 (2026-09-18)
-------------------
* v2.16.1
* Contributors: Masayoshi Dohi

2.16.0 (2026-07-29)
-------------------
* Add description
* 0.0.0 -> 2.16.0
* Merge branch 'feature/english_translation' into jazzy
* delete unused packages
* Contributors: Masayoshi Dohi

2.15.0 (2026-06-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* Merge pull request `#7 <https://github.com/TobasFlightControl/tobas/issues/7>`_ from TobasFlightControl/feature/objetc_avoidance
  Feature/objetc avoidance
* add license
* Merge branch 'jazzy-dev' into feature/objetc_avoidance
* Merge branch 'jazzy-dev' into jazzy
* object avoidance draft
* カメラ系のパッケージをtobas_camera以下にまとめた
* Merge pull request `#4 <https://github.com/TobasFlightControl/tobas/issues/4>`_ from TobasFlightControl/feature/refine_img_processing
  Feature/refine img processing
* fix: merge side effects
* Merge branch 'release/v2.12' into feature/refine_img_processing
* Contributors: Masayoshi Dohi, Tetsuka Daiki, ok10171

2.12.1 (2026-02-18 12:13:14 +0900)
----------------------------------

2.12.0 (2026-02-18 12:13:14 +0900)
----------------------------------

2.11.0 (2026-02-13)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* move messages
* Merge branch 'feature/mission_execution' into jazzy-dev
* ミッション実行用のノードを1箇所に統合
* Contributors: Masayoshi Dohi

2.10.0 (2026-01-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* Merge pull request `#2 <https://github.com/TobasFlightControl/tobas/issues/2>`_ from TobasFlightControl/feature/camera_driver_rebase
  Feature/camera driver rebase
* add: tobas_img_processing
* Merge branch 'feature/version' into jazzy-dev
* add: tobas_version
* rename: tobas_matrix_euler_conversion -> tobas_debug_tools
* rename: tobas_health_monitor -> tobas_failsafe
* move: tobas_gazebo
* change: Pre-Arm Check, Post-Arm CheckをVehicle Healthにまとめた
* change: 加速度から振動レベルを計算
* Contributors: Masayoshi Dohi, ok10171

2.8.0 (2025-09-25)
------------------
* Merge branch 'jazzy-dev' into jazzy
* Merge branch 'feature/impl_gazebo_joint_controller' into jazzy-dev
* add: Add JointStateBridgeNode
* add: tobas_connection_monitor
* Contributors: Masayoshi Dohi

2.7.0 (2025-09-09)
------------------
* Merge branch 'jazzy-develop' into jazzy
* refactor
* Merge branch 'feature/network_settings' into jazzy-develop
* move: wpa_supplicant_parser
* move: tobas_git
* move: tobas_keyboard
* Merge branch 'jazzy-develop' into jazzy
* Merge branch 'feature/define_uadf' into jazzy-develop
* add: Add tobas_xml_tools
* change maintainer email
* modify: BMM150
* rename: tobas_std_toolsの時刻系の要素をtobas_time_toolsに移植
* Merge branch 'jazzy-develop' into feature/mag_drivers
* Merge branch 'jazzy-develop' into jazzy
* cmake version: 3.10 -> 3.25
* delete: xml version
* add pkg: tobas_git
* Merge branch 'develop'
* delete: tobas_rqt_py, tobas_gui_teleop
* Merge branch 'develop'
* tobas_std_toolsからtobas_string_toolsを分離
* .
* delete: tobas_urdf_tools_py
* delete: wpa_supplicant_parser_py
* delete: tobas_kdl_conversions_py
* delete: tobas_rclpy
* tobas_linear_control -> tobas_control
* Merge branch 'develop'
* wip: implement SQP
* Merge branch 'develop'
* .
* Merge remote-tracking branch 'origin/feature/ros1_to_ros2' into develop
* add: wpa_supplicant_parser
* tobas_rqt_tools -> tobas_rqt_py
* TypeAdapterパッケージを分離
* wip
* impl: tobas_drone_server
* .
* wip
* catkin -> ament
* wip
* .
* format="2" -> format="3"
* ros2: tobas_ros_tools
* edit: package.xmls
* Merge branch 'develop' into main
* add package: tobas_math
* add: tobas_linux
* キーボード関連をtobas_keyboardに移動
* LPFをtobas_dspに移行
* add: tobas_eigen_msgs
* Merge branch 'develop' into main
* インストールできるよう修正
* wip: URDFの更新機能
* Merge branch 'develop' into main
* メタパッケージを作成
* Contributors: Masa0u0, Masayoshi Dohi, dohi, ok10171
