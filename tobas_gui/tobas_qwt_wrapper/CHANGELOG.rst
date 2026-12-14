^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tobas_qwt_wrapper
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.16.11 (2026-12-14)
--------------------

2.16.10 (2026-11-21)
--------------------
* modify: Backport adaptive GUI layouts to Jazzy
  Backport layout changes from e61bc6fe1 and 740d47e35 to the Qt 5 GUI.
  Preserve existing APIs, parameter keys, value ranges, and ROS behavior.
  Validate all 14 affected packages, pre-commit checks, settings round
  trips against the previous version, and GUI checks at 1x and 2x scale.
* Contributors: Masayoshi Dohi

2.16.9 (2026-10-19)
-------------------

2.16.8 (2026-10-16)
-------------------

2.16.7 (2026-10-14)
-------------------

2.16.6 (2026-10-03)
-------------------

2.16.5 (2026-09-26)
-------------------
* Add dependencies
* Contributors: Masayoshi Dohi

2.16.4 (2026-09-25)
-------------------

2.16.3 (2026-09-25)
-------------------

2.16.2 (2026-09-22)
-------------------
* revert version
* update CHANGELOG.rst
* modify: Bump version to 2.16.2
* fix: Backport Jenkins build fixes to Jazzy
* Contributors: Masayoshi Dohi

2.16.1 (2026-09-18)
-------------------
* v2.16.1
* Contributors: Masayoshi Dohi

2.16.0 (2026-07-29)
-------------------
* Add description
* 0.0.0 -> 2.16.0
* Merge branch 'feature/gcs_layout' into jazzy
* style: use explicit decimal literals
* English translation
* Merge branch 'feature/english_translation' into jazzy
* English translation
* Contributors: Masayoshi Dohi

2.15.0 (2026-06-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* レイテンシのヒストグラムを追加
* Merge branch 'jazzy-dev' into jazzy
* add license
* add license
* Merge branch 'feature/add_namespace' into jazzy-dev
* Merge branch 'jazzy-dev' into feature/objetc_avoidance
* add namespace
* Merge branch 'jazzy-dev' into jazzy
* add compile option: -Wswitch-enum
* Contributors: Masayoshi Dohi, Tetsuka Daiki

2.12.1 (2026-02-18 12:13:14 +0900)
----------------------------------

2.12.0 (2026-02-18 12:13:14 +0900)
----------------------------------

2.11.0 (2026-02-13)
-------------------

2.10.0 (2026-01-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* change: ログにESC通信状態を追加
* Contributors: Masayoshi Dohi

2.8.0 (2025-09-25)
------------------
* Merge branch 'jazzy-dev' into jazzy
* edit cmakes
* clear, setTimeScaleを基底クラスに定義
* Contributors: Masayoshi Dohi

2.7.0 (2025-09-09)
------------------
* Merge branch 'jazzy-develop' into jazzy
* .
* コンパイルオプションを追加
* Delete OS checks
* Merge branch 'feature/network_settings' into jazzy-develop
* delete: XXX:
* modify: CMakeLists.txt
* Merge branch 'jazzy-develop' into jazzy
* change maintainer email
* Merge branch 'jazzy-develop' into feature/mag_drivers
* Merge branch 'jazzy-develop' into jazzy
* .
* fix: Fix wild cards: [^.]* -> *
* cmake version: 3.10 -> 3.25
* CONFIGURE_DEPENDS
* messageのモードをSTATUSに
* refactor: インクルードパスを編集
* sort includes
* change: include order & group
* cmake-format
* delete: xml version
* qwt::QwtPlotCurveWrapperを値で保持
* Merge branch 'develop'
* SHARED -> STATIC
* fix
* .
* add: tobas_qwt_wrapper
* Contributors: Masayoshi Dohi, dohi, ok10171
