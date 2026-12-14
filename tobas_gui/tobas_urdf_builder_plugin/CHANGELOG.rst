^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tobas_urdf_builder_plugin
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.16.11 (2026-12-14)
--------------------

2.16.10 (2026-11-21)
--------------------
* Merge branch 'feature/refine-gui-layout' into jazzy
* fix: Align backported GUI layouts and includes
  Match the source layouts for robot property spacing, flight log panel
  proportions, command margins, project path width, and settings titles.
  Size plot selectors to their contents to avoid clipped text.
  Group and alphabetize includes according to the C++ coding rules.
  Validation: 14 GUI package builds and pre-commit passed. Normal and
  high-DPI GUI checks passed; 168 saved-setting entries matched the
  baseline.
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

2.16.4 (2026-09-25)
-------------------

2.16.3 (2026-09-25)
-------------------
* fix: Backport remaining Jenkins build fixes
  Backport the six fix/jenkin-build commits from 978fce779 through
  90e093ae3, merged into rolling by 6042bef53.
  Declare Eigen, Qt and Boost dependencies, remove the unused OpenBLAS
  and Boost array dependencies, and replace Boost polymorphic casts
  with standard C++ casts.
  Preserve Jazzy-specific code and apply the property-tree change at
  its existing package location.
* Contributors: Masayoshi Dohi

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
* Merge branch 'feature/gcs_layout' into jazzy
* style: use explicit decimal literals
* Merge branch 'feature/english_translation' into jazzy
* English translation
* Contributors: Masayoshi Dohi

2.15.0 (2026-06-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* QOverload -> qOverload
* Merge branch 'jazzy-dev' into jazzy
* add license
* add license
* do not use native dialog
* Merge branch 'feature/add_namespace' into jazzy-dev
* delete unecessary namespace specifications
* add namespace
* Merge branch 'jazzy-dev' into feature/objetc_avoidance
* add namespace
* Merge branch 'jazzy-dev' into jazzy
* add compile option: -Wswitch-enum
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
* 不要な定義を削除
* rename: URDFBuilderPanel -> UrdfBuilderPanel
* Contributors: Masayoshi Dohi

2.10.0 (2026-01-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* tobas_std -> tbs
* move: widget_item.xpp
* Contributors: Masayoshi Dohi

2.8.0 (2025-09-25)
------------------
* Merge branch 'jazzy-dev' into jazzy
* edit cmakes
* 不要なインストールを削除
* リンクエラーを検出
* modify: blockSignals -> QSignalBlocker
* Contributors: Masayoshi Dohi

2.7.0 (2025-09-09)
------------------
* Merge branch 'jazzy-develop' into jazzy
* modify: rcutils_get_env -> ros2::getEnvなど
* modify: URDF関連のコードを別パッケージに分離
* .
* .
* コンパイルオプションを追加
* Delete OS checks
* modify: PropertyServerの名前空間を削除
* modify
* Merge branch 'feature/network_settings' into jazzy-develop
* modify: Remove kTitle
* modify: CMakeLists.txt
* CMAKE_AUTOMOCを活用
* .
* Merge branch 'jazzy-develop' into jazzy
* add: urdf_exporter.xpp
* Merge branch 'feature/define_uadf' into jazzy-develop
* .
* 一時的にexportURDFのdeprecated警告を抑制
* change: ROS Packageのページを消し，親ディレクトリとプロジェクト名をSaveダイアログで入力
* modify: format
* change maintainer email
* modify: Delete using namespace std;
* rename: urdf_builder -> ub
* change: 各アプリケーション専用のアイコンを作成
* fix: デスクトップアイコンが表示されない問題
* Merge branch 'jazzy-develop' into feature/mag_drivers
* Merge branch 'jazzy-develop' into jazzy
* .
* fix: Fix wild cards: [^.]* -> *
* cmake version: 3.10 -> 3.25
* CONFIGURE_DEPENDS
* messageのモードをSTATUSに
* refactor: インクルードパスを編集
* refactor: インクルードを最小限に
* sort includes
* change: include order & group
* change: include order & group
* cmake-format
* clang-format
* clang-format
* clang-format
* clang-format
* clang-format
* delete: xml version
* fix
* qobject_cast -> qt::qPointerCast
* Merge commit 'd9019f46cc95d0aa84d4c1ecd6220edb6b4c7357'
* Merge branch 'feature/delete_euler_topic' into develop
* "euler"トピックを削除
* smart_ptr = nullptr -> smart_ptr.reset
* == nullptrを書き換え
* != nullptrを書き換え
* Merge branch 'feature/support_engine' into develop
* change cast method
* Merge branch 'develop'
* fix
* URDF Builderを移動など
* Contributors: Masayoshi Dohi, dohi, ok10171
