^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tobas_ros_interface
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* PWMコマンドのインターフェースを追加
* Contributors: Masayoshi Dohi

2.16.0 (2026-07-29)
-------------------
* Add description
* 0.0.0 -> 2.16.0
* heartbeat_senderをcomponentで実行
* Merge branch 'feature/english_translation' into jazzy
* wip
* Contributors: Masayoshi Dohi

2.15.0 (2026-06-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* Merge branch 'feature/save_rpm_control_gain_in_project_folder' into jazzy-dev
* done
* Rotor Control Gain -> RPM Control Gain
* .
* .
* .
* modify: 分割コンパイル
* .
* MessageのQoSをreliable, 1000に
* Merge branch 'jazzy-dev' into jazzy
* add license
* add license
* Merge branch 'feature/add_namespace' into jazzy-dev
* delete unecessary namespace specifications
* .
* Merge branch 'jazzy-dev' into feature/objetc_avoidance
* add namespace
* Merge branch 'jazzy-dev' into jazzy
* Merge branch 'feature/smooth_command_switching' into jazzy-dev
* NodeOptoinsをC++側で固定
  不要な処理を行わないように
* お度目取りメッセージをOdometryからOdometryWithCovarianceStampedに変更
* add compile option: -Wswitch-enum
* PosVelコマンドにAccを追加
* fix
* edit qos
* tobas_constantsをファイル分割
* Merge branch 'release/v2.12' into feature/refine_img_processing
* Contributors: Masayoshi Dohi, Tetsuka Daiki, ok10171

2.12.1 (2026-02-18 12:13:14 +0900)
----------------------------------

2.12.0 (2026-02-18 12:13:14 +0900)
----------------------------------

2.11.0 (2026-02-13)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* external_poseのリモートIFを追加
* .
* アクションのインターフェースを作成．ビルドを通した．テストはまだ．
* wait_for_service -> service_is_ready
* .
* .
* Contributors: Masayoshi Dohi

2.10.0 (2026-01-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* modify: move -> std::move
* change: Pre-Arm Check, Post-Arm CheckをVehicle Healthにまとめた
* Contributors: Masayoshi Dohi

2.8.0 (2025-09-25)
------------------
* Merge branch 'jazzy-dev' into jazzy
* edit cmakes
* .
* Contributors: Masayoshi Dohi

2.7.0 (2025-09-09)
------------------
* Merge branch 'jazzy-develop' into jazzy
* change: RCコマンドのリモートインターフェースを追加
* modify: キャリブレーションが済んでいることをタブの色で表示
* .
* コンパイルオプションを追加
* メッセージを移動など
* メッセージを移動など
* refactor
* Contributors: Masayoshi Dohi
