# ソースコード解説

このガイドは軌道実行中心の現行構成を説明する。具体的な起動・教示・再生・LeRobot接続は[README](../../README.md)を参照。

1. [コアと軌道数学](01_core.md)
2. [通信・ドライバ・ROS型](02_driver_and_interfaces.md)
3. [軌道実行とインターロック](03_control.md)
4. [モデル・起動・RViz](04_description_and_bringup.md)
5. [外部API・教示・再生ツール](05_api_and_tools.md)
6. [変更箇所と検証の進め方](06_development.md)

## ファイルの読み順

`trajectory.py` → `trajectory_server.py` → `command_router.py` → `motor_io_node.py` → `bus.py`で指令経路を追う。外部接続は`trajectory_client.py`、教示は`teach_repeat.py`、起動全体は`follower.launch.py`を見る。

## ディレクトリ

| パッケージ | 責務 |
|---|---|
| dynamixel_arm_core | ROS非依存設定・角度変換・通信抽象・軌道検査 |
| dynamixel_arm_driver | 実機ポート所有と周期状態取得／簡易シミュレータ |
| dynamixel_arm_interfaces | 状態と制御権・停止・復旧サービスの型 |
| dynamixel_arm_control | 軌道action窓口、モード、出力許可 |
| dynamixel_arm_description | URDF、ros2_control、JTC設定、RViz設定 |
| dynamixel_arm_api | Python状態取得・軌道送信API |
| dynamixel_arm_tools | 記録・検査・プレビュー・再生・校正診断 |
| dynamixel_arm_bringup | 再生・教示・リーダーのlaunchと設定例 |
| topic_based_ros2_control | ROS JointStateとros2_controlの接続プラグイン |

`arm_CAD`は実機モデルの設計根拠、`runtime_configs`は運用設定、`examples`は軌道と外部接続例。`diagnostics`には既存の実機測定記録がある。これらは制御・校正・検証の資料として維持する。
