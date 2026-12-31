# リポジトリの作業案内

このリポジトリは ROS 2 Jazzy を使う CRANE-X7 の睡眠モデル（活動度・眠気・手振り検出・LED・睡眠表現）です。

## 作業前に確認する資料

1. `README.md` — 全体構成と機能ごとの単体起動方法
2. `src/arm_control/README.md` — トピック・サービス一覧、launch 一覧、手振り用 venv セットアップ
3. `src/arm_control/DESIGN.md` — 設計判断の結論と未解決課題
4. `src/arm_control/HARDWARE_MOTION.md` — 実機を扱う場合の安全手順

## リポジトリ構成とルール

- 自作パッケージは `src/arm_control/`（`ament_cmake`）。ノードは Python スクリプトのまま `lib/arm_control` にインストールする。
- `src/crane_x7_ros/` は公式の Git サブモジュールなので直接書き換えない。依存の扱いは `src/arm_control/THIRD_PARTY.md` を参照する。
- `src/crane_x7_description/` は非商用使用許諾規約のため同梱せず、`crane_x7.repos` で取得する（Git 管理対象外）。
- `build/`、`install/`、`log/`、`__pycache__/`、`.venv-mediapipe/`、`models/`、`src/crane_x7_description/`、生成された検証結果や認証情報をコミットしない。
- 実機のドライバ起動・動作指令はエージェントから送らず、実機操作はユーザーが行う。実行していない実機・GUI 検証を完了扱いにしない。

## テストコマンド（画面・実機を起動しない）

```bash
source /opt/ros/jazzy/setup.bash
colcon test --packages-select arm_control
```

個別実行する場合：

```bash
python3 -m unittest discover -s src/arm_control/tests -v
python3 src/arm_control/simulation/test_drowsiness.py
python3 src/arm_control/simulation/test_drowsiness_expression.py
python3 src/arm_control/simulation/test_sleep_expression.py
```
