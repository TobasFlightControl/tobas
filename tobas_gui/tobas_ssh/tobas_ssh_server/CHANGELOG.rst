^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tobas_ssh_server
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.16.11 (2026-12-14)
--------------------
* fix: Return SCP results on transfer errors
* Contributors: Masayoshi Dohi

2.16.10 (2026-11-21)
--------------------

2.16.9 (2026-10-19)
-------------------

2.16.8 (2026-10-16)
-------------------

2.16.7 (2026-10-14)
-------------------

2.16.6 (2026-10-03)
-------------------
* fix: Handle Python packages without tests
  (cherry picked from commit 904ef978849656459fe6c07fa8466ec03523c721)
* Contributors: Masayoshi Dohi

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
* .
* Merge branch 'feature/english_translation' into jazzy
* English translation
* Contributors: Masayoshi Dohi

2.15.0 (2026-06-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* rsync: prune-empty-dirs
* rsyncでファイルの内容のみを見る
* Merge branch 'feature/scp-progress' into jazzy-dev
* ScpGetと同様にScpPutをアクションに
* インターバルを制限
* scp_getをアクションに
* scp_getをサービスからアクションに
* Merge branch 'jazzy-dev' into jazzy
* .
* add license
* add license
* Contributors: Masayoshi Dohi

2.12.1 (2026-02-18 12:13:14 +0900)
----------------------------------

2.12.0 (2026-02-18 12:13:14 +0900)
----------------------------------

2.11.0 (2026-02-13)
-------------------

2.10.0 (2026-01-29)
-------------------
* Merge branch 'jazzy-dev' into jazzy
* fix
* modify: SSHClient -> SshClient
* cpではなくrsyncで確実に同期
* modify: 親ディレクトリの判定を賢く
* modify: cp -> mv
* 除外ディレクトリはまるごと送信しない
* Contributors: Masayoshi Dohi

2.8.0 (2025-09-25)
------------------
* Merge branch 'jazzy-dev' into jazzy
* change: デフォルトではknown_hostsに入ってなくても許可
* Contributors: Masayoshi Dohi

2.7.0 (2025-09-09)
------------------
* Merge branch 'jazzy-develop' into jazzy
* .
* fix: ssh_server_node.py
* wip: Remote Connection
* Merge branch 'feature/network_settings' into jazzy-develop
* delete: XXX:
* move: tobas_ssh
* Contributors: Masayoshi Dohi
