^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tobas_components_rt
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.16.11 (2026-12-14)
--------------------

2.16.10 (2026-11-21)
--------------------

2.16.9 (2026-10-19)
-------------------
* fix: Serialize component load and unload
  Serialize component construction and destruction across managers to
  prevent plugin unloads in constructors from racing with library loads.
  Match the rolling implementation and remove the factory-only loader cache.
* Contributors: Masayoshi Dohi

2.16.8 (2026-10-16)
-------------------

2.16.7 (2026-10-14)
-------------------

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
* .
* .
* .
* load, unloadを排他処理にする必要はなし
* 同じタイマーイベントは高々1つだけキューに入れる
* ExecutorをSingleThreadedExecutorからrclcpp::experimental::executors::EventsExecutorに変更
* English translation
* Merge branch 'feature/english_translation' into jazzy
* wip
* Contributors: Masayoshi Dohi

2.15.0 (2026-06-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* Merge branch 'feature/refactor_rviz_plugin' into jazzy-dev
* refactor
* add license
* add license
* Merge branch 'feature/add_namespace' into jazzy-dev
* Merge branch 'jazzy-dev' into feature/objetc_avoidance
* tobas_components_rt
* Merge branch 'jazzy-dev' into jazzy
* Merge branch 'feature/smooth_command_switching' into jazzy-dev
* disable type description services
* .
* fix node options
* NodeOptoinsをC++側で固定
  不要な処理を行わないように
* add compile option: -Wswitch-enum
* Merge branch 'release/v2.12' into feature/refine_img_processing
* change: リアルタイム優先度を下げた
* Contributors: Masayoshi Dohi, Tetsuka Daiki, ok10171

2.12.1 (2026-02-18 12:13:14 +0900)
----------------------------------

2.12.0 (2026-02-18 12:13:14 +0900)
----------------------------------
* Merge branch 'jazzy-dev' into release/v2.12
* fix
* Merge branch 'jazzy-dev' into jazzy
* .
* .
* .
* .
* .
* refactor
* Contributors: Masayoshi Dohi

2.11.0 (2026-02-13)
-------------------

2.10.0 (2026-01-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* .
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
* .
* コンパイルオプションを追加
* refactor
* Contributors: Masayoshi Dohi
