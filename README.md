# Dynamixel 6軸ロボットアーム 基礎制御

XM430/XM540を用いた6軸＋グリッパの基礎制御を、LeRobot/VLAプロジェクトから分離して再利用するためのROS 2ワークスペースです。Dynamixel通信とリーダー追従はMoveItに依存せず、必要な運転時だけMoveIt 2を追加します。

> 現在の実機ID、原点、回転方向、可動域、リンク寸法、質量は未確定のため例または仮値です。実機を接続する前に必ず置き換えてください。物理非常停止も別途用意してください。

## パッケージ構成

| パッケージ | 責務 | MoveIt依存 |
|---|---|---:|
| `dynamixel_arm_core` | 型付き設定、角度変換、SDK通信、同期読書き | なし |
| `dynamixel_arm_driver` | 1台のアームとROS 2トピックの橋渡し | なし |
| `dynamixel_arm_interfaces` | 制御権・停止・状態の独自msg/srv | なし |
| `dynamixel_arm_control` | モード管理、指令選択、リーダー変換 | なし |
| `dynamixel_arm_description` | URDF/xacro、ros2_control、RViz2 | なし |
| `dynamixel_arm_teleop` | キーボードをServo指令へ変換 | あり |
| `dynamixel_arm_moveit_config` | SRDF、運動学、計画、Servo | あり |
| `dynamixel_arm_api` | LeRobot等に公開する同期Python API | なし |
| `dynamixel_arm_bringup` | 構成別launchと実機設定例 | 選択的 |
| `dynamixel_arm_tools` | 読取専用バス走査、設定検査 | なし |

詳細は [設計](docs/architecture.md)、[ROSインターフェース](docs/interfaces.md)、[安全と実機設定](docs/safety.md) を参照してください。

## 主な起動構成

- `follower.launch.py`: フォロワー、制御モード、ros2_control、TF
- `leader.launch.py`: リーダーを読取専用・Torque OFFで起動
- `leader_follower.launch.py`: デッドマン入力付きの直接教示
- `keyboard_servo.launch.py`: フォロワー＋MoveIt Servo＋キーボード
- `gamepad_servo.launch.py`: フォロワー＋MoveIt Servo＋DualShock 4
- `lerobot_ready.launch.py`: リーダーとフォロワーを独立起動し、外部収録へ公開
- `dynamixel_arm_description/display.launch.py`: MoveItなしのRViz2可視化

設定の出発点は `src/dynamixel_arm_bringup/config/*.example.yaml` です。例を複製し、USBポート、各ID、`zero_position_raw`、`direction`、可動域、速度を校正値へ変更します。

## LeRobot側から使う境界

別ディレクトリに作るLeRobotアダプタは、原則として `dynamixel_arm_api.ArmClient` のみに依存させます。

```python
from dynamixel_arm_api import ArmClient

with ArmClient(namespace="/follower", owner="lerobot_record") as arm:
    arm.wait_until_ready()
    arm.acquire_control()
    observation = arm.observation()
    arm.send_joint_positions(observation.position)
```

カメラ画像、言語指示、データセット形式、VLAモデル、学習処理はこのリポジトリへ入れず、LeRobot側で管理します。関節名と単位（rad、rad/s、N·m相当）を両側の契約とします。

## 実機投入前に確定する項目

1. URDFのリンク寸法、関節軸、原点、質量、慣性、衝突形状
2. 各DynamixelのID、正確な型式番号、ゼロ点、回転方向、減速比
3. 機械的可動域、最大速度、1周期の最大指令変化量
4. XM430/XM540各型式に対応する電流―トルク換算値
5. ROS 2ディストリビューションに対応するMoveIt Servoとtopic-based ros2_controlの設定名

このコードは研究開発用の土台です。人や物へ接触し得る運転では、ソフトウェア停止とは独立した非常停止、電源遮断、速度制限、作業領域制限を用意してください。
