^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tobas_urdf_builder
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
* コメント改善
* Merge branch 'feature/english_translation' into jazzy
* English translation
* Contributors: Masayoshi Dohi

2.15.0 (2026-06-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* add license
* add license
* fix: コマンドライン引数をROSノードに反映
* UUID名前空間の中に入れて競合しないように
* Merge branch 'feature/add_namespace' into jazzy-dev
* Merge branch 'jazzy-dev' into feature/objetc_avoidance
* add namespace
* QDebugに着色
* Merge branch 'jazzy-dev' into jazzy
* add compile option: -Wswitch-enum
* Merge branch 'release/v2.12' into feature/refine_img_processing
* .
* Contributors: Masayoshi Dohi, Tetsuka Daiki, ok10171

2.12.1 (2026-02-18 12:13:14 +0900)
----------------------------------

2.12.0 (2026-02-18 12:13:14 +0900)
----------------------------------
* Merge branch 'jazzy-dev' into jazzy
* remove unnecessary installation
* Contributors: Masayoshi Dohi

2.11.0 (2026-02-13)
-------------------

2.10.0 (2026-01-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* modify: 環境変数の設定方法
* Merge branch 'jazzy-dev' into jazzy
* change: SAとGCSでプロジェクトのバージョンチェック
* change: バージョンファイルを保存
* modify: GUIのタイトルにバージョンを表示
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
* modify: gui::common -> gui::cmn
* modify: 不要なインストール，エクスポートを削除
* .
* コンパイルオプションを追加
* Delete OS checks
* change: property_server, ssh_serverの通信範囲をLOCALONLYに
* modify: PropertyServerの名前空間を削除
* modify: Add getPkgShareDir()
* modify
* Merge branch 'feature/network_settings' into jazzy-develop
* modify: Remove kTitle
* modify: CMakeLists.txt
* CMAKE_AUTOMOCを活用
* Merge branch 'jazzy-develop' into jazzy
* Merge branch 'feature/define_uadf' into jazzy-develop
* delete: reset()
* change maintainer email
* rename: urdf_builder -> ub
* change: 各アプリケーション専用のアイコンを作成
* fix: デスクトップアイコンが表示されない問題
* change: URDF BuilderとSetup Assistantを別アプリに
* Merge branch 'jazzy-develop' into feature/mag_drivers
* RvizでX11を指定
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
* Merge branch 'develop'
* SHARED -> STATIC
* rviz依存のコードをtobas_rviz_wrapperに移動
* シミュレーションの開始，終了時に各ウィジェットをリセット
* .
* URDF Builderを移動など
* rename: urdf_builder -> tobas_urdf_builder
* Contributors: Masayoshi Dohi, dohi, ok10171
