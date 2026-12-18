# CRANE-X7 依存コードの取得元

2026-10-26 に旧ワークスペースからチームリポジトリへ移行し、2026-11-16 にこのリポジトリへ移しました。
`src/crane_x7_ros` は、2026-12-14 に同梱（通常のファイル）から公式リポジトリの Git サブモジュールへ変えました。
中身は書き換えません。`git submodule update --init` で下記のコミットを取得します。
`src/crane_x7_description` はRT Corporationの非商用使用許諾規約のため同梱せず、ルートの `crane_x7.repos` で
下記のコミットを公式リポジトリから取得します。
ルートの LICENSE（`src/arm_control` に適用）とは別に、それぞれの利用条件が適用されます。

| ディレクトリ（リポジトリルート基準） | 取得元 | コミット | ライセンス |
| --- | --- | --- | --- |
| `src/crane_x7_ros`（サブモジュール） | https://github.com/rt-net/crane_x7_ros | `3761ab179dbcbd7432b28968340e2225978006de` | Apache License 2.0（サブモジュール内の LICENSE 参照） |
| `src/crane_x7_description`（同梱しない） | https://github.com/rt-net/crane_x7_description | `61865950f741f0d5a35e28eb0a7d2501cac86e7b` | RT Corporation 非商用使用許諾規約（取得後の LICENSE 参照） |

どちらにもローカル修正はありません。

## 公式の launch を元にした自作 launch

公式の launch を書き換える代わりに、変更した版を `src/arm_control` に置いています。
この2ファイルは crane_x7_ros（上記コミット）の派生で、RT Corporation の著作権表示を残し、
Apache License 2.0 が適用されます（ルートの BSD 3-Clause の対象外）。変更点は各ファイルの先頭にも書いています。

`src/arm_control/launch/hardware_control.launch.py`（元：`crane_x7_control/launch/crane_x7_control.launch.py`）:
`control_update_rate`引数を追加し、controller_managerの周期を起動時に上書き可能にした。
標準値200 Hzは維持する。実機用`hardware_activity.launch.py`では50 Hzを指定する。
2026-11-02の実機ログで読み取りが約11〜16 msかかり、200 Hzの5 ms周期を超過していたため。
コントローラの関節・インターフェースや実機ドライバのC++コードは変更していない。

`src/arm_control/launch/gazebo_with_table.launch.py`（元：`crane_x7_gazebo/launch/crane_x7_with_table.launch.py`）:
Gazebo のサーバーとGUIを別プロセスとしてlaunchから管理し、シェル経由の起動を廃止。
どちらかの終了時にlaunch全体を終了し、サーバーが残る問題を修正。
`gazebo_gui` 引数でGUI表示を切り替え可能にしました。

公式のコミットを上げるときは、元の launch の変更をこの2ファイルへ手で反映します。
