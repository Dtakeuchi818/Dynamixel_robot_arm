# ソースコード詳解

このディレクトリは、Dynamixel 7個（6軸＋グリッパ）で構成したロボットアームの基礎制御プログラムを、ソースコードの処理単位で説明するための資料です。

環境構築、ビルド、実行コマンド、実機設定値の決め方は、リポジトリ直下の [`README.md`](../../README.md) を参照してください。ここでは「その操作をすると、どのコードがどの順序で働くか」に重点を置きます。

> 注意: URDFの寸法・質量・慣性、DynamixelのID・モデル番号・原点・可動範囲などには仮値が含まれます。コードを理解するための資料であり、実機設定の安全性を保証するものではありません。

## 推奨する読み順

低レイヤから読む場合は、次の順番が理解しやすいです。

1. [01_core.md](01_core.md) — ROS 2に依存しない設定、単位変換、通信抽象化、Dynamixelバス
2. [02_driver_and_interfaces.md](02_driver_and_interfaces.md) — ROSメッセージ／サービスと実機I/Oノード
3. [03_control.md](03_control.md) — 制御権、モード、指令ルータ、リーダー・フォロワー変換
4. [04_description_and_moveit.md](04_description_and_moveit.md) — URDF、ros2_control、RViz2、MoveIt 2、MoveIt Servo
5. [05_teleop_api_tools.md](05_teleop_api_tools.md) — キーボード／ゲームパッド、LeRobot向けAPI、診断ツール
6. [06_launch_and_build.md](06_launch_and_build.md) — launchの合成、パッケージ登録、ビルド定義

最初に動作全体を把握したい場合は、このページの「全体のデータフロー」を読んでから、関心のある章へ進んでください。

## パッケージの依存方向

依存関係は、おおむね次の一方向です。`dynamixel_arm_core`をROS 2非依存にしているため、通信・設定・単位変換だけを別用途から再利用できます。

```text
dynamixel_arm_core
  ↑
dynamixel_arm_driver ───────→ Dynamixel実機
  └─ joint_command_simulator → 模擬関節状態 → TF / RViz2
  ↑
dynamixel_arm_control ← dynamixel_arm_interfaces
  ↑               ↑
ros2_control      dynamixel_arm_api ← LeRobot側プログラム
  ↑
MoveIt / MoveIt Servo ← dynamixel_arm_teleop

dynamixel_arm_description ── URDF・TF・RViz2・ros2_control記述
dynamixel_arm_moveit_config ─ MoveItの意味モデル・計画・Servo設定
dynamixel_arm_bringup ────── 上記ノード群の起動構成
dynamixel_arm_tools ──────── 設定検査・Dynamixel探索
```

## 全体のデータフロー

### 実機状態を読み出す経路

```text
XM430 / XM540
  ↓ Protocol 2.0 Sync Read
DynamixelSdkTransport
  ↓ bytes
DynamixelBus.read_snapshot()
  ↓ ArmSnapshot（rad、rad/s、A、V、℃）
MotorIoNode
  ↓ sensor_msgs/JointState
/follower/hardware/joint_states
  ↓ topic_based_ros2_control
joint_state_broadcaster
  ↓
/follower/joint_states
  ├─ robot_state_publisher → /tf → RViz2
  ├─ MoveIt / MoveIt Servo
  ├─ CommandRouter（HOLD用の現在姿勢）
  └─ ArmClient → LeRobot側の観測
```

### 位置指令を実機へ送る経路

```text
入力元
  ├─ リーダーアーム → /follower/commands/leader
  ├─ LeRobot        → /follower/commands/lerobot
  ├─ MoveIt         → ros2_control → /follower/commands/ros2_control
  ├─ 再生            → /follower/commands/replay
  └─ 校正            → /follower/commands/calibration
          ↓ 現在のcontrol_modeと一致する入力だけ許可
      CommandRouter
          ↓ /follower/hardware/joint_commands
      MotorIoNode
          ↓ 変化量制限・関節範囲制限
      DynamixelBus.write_positions()
          ↓ Sync Write / Goal Position
      XM430 / XM540
```

`CommandRouter`が複数の指令元を1本に絞り、`MotorIoNode`と`DynamixelBus`が最終的な安全制限を掛けます。MoveItを使わないリーダー追従やLeRobot実行も、ルータ以降は同じ実機経路を使用します。

## 共通の設計上の約束

### 関節名

全レイヤで次の名前を共通契約として使います。

```text
joint_1, joint_2, joint_3, joint_4, joint_5, joint_6, gripper_joint
```

YAML、URDF、SRDF、ros2_control、MoveIt、リーダー写像、LeRobot側のキーが一致している必要があります。

### 単位

- 角度: rad
- 角速度: rad/s
- 電流: A
- 電圧: V
- 温度: ℃
- ROS時刻: 秒＋ナノ秒。外部APIでは秒の浮動小数点数
- Dynamixel内部値: Control Table上の整数値。`dynamixel_arm_core`の外には原則出しません。

### 部分関節指令

`sensor_msgs/JointState`の`name`と`position`で指令を表します。全関節を必ず含める必要はありません。ドライバは指定されなかった関節について、直前に適用した目標位置を維持します。

### 安全機構の役割分担

- 設定読込時: 重複ID、関節範囲、リーダーのTorque ON矛盾などを拒否
- バス層: 読取専用アームへの書込み、未知の関節名を拒否
- ドライバ層: NaN／無限大、過大な1周期変化、指令途絶を処理
- 制御層: 同時に複数の指令元が実機へ届くことを防止
- MoveIt層: 運動学、関節制限、自己衝突・環境衝突、特異点近傍を処理
- Dynamixel本体: Bus Watchdogにより通信途絶後の指令継続を抑止

これらは物理非常停止の代替ではありません。`Stop.srv`もソフトウェア上のモード遷移です。

## ファイル対応表

### `dynamixel_arm_core`

| ファイル | 解説 |
|---|---|
| `configuration.py` | [01_core.md](01_core.md#configurationpy設定ファイルの型付けと検証) |
| `control_table.py` | [01_core.md](01_core.md#control_tablepycontrol-table定義) |
| `joint_converter.py` | [01_core.md](01_core.md#joint_converterpy生値と関節単位の変換) |
| `types.py` / `exceptions.py` | [01_core.md](01_core.md#typespyとexceptionspy公開データ型と例外) |
| `transport/base.py` | [01_core.md](01_core.md#transportbasepy通信インターフェース) |
| `transport/dynamixel_sdk.py` | [01_core.md](01_core.md#transportdynamixel_sdkpy実機通信) |
| `transport/fake.py` | [01_core.md](01_core.md#transportfakepyメモリ上の代替通信) |
| `bus.py` | [01_core.md](01_core.md#buspy7個のモータを1台のアームとして扱う) |

### ROS 2インターフェースと実機ドライバ

| ファイル | 解説 |
|---|---|
| `msg/ArmStatus.msg` | [02_driver_and_interfaces.md](02_driver_and_interfaces.md#armstatusmsg) |
| `srv/*.srv` | [02_driver_and_interfaces.md](02_driver_and_interfaces.md#サービス定義) |
| `motor_io_node.py` | [02_driver_and_interfaces.md](02_driver_and_interfaces.md#motor_io_nodepy) |
| `joint_command_simulator.py` | [02_driver_and_interfaces.md](02_driver_and_interfaces.md#joint_command_simulatorpy) |

### 制御

| ファイル | 解説 |
|---|---|
| `mode_manager.py` | [03_control.md](03_control.md#mode_managerpy) |
| `command_router.py` | [03_control.md](03_control.md#command_routerpy) |
| `leader_follower_mapper.py` | [03_control.md](03_control.md#leader_follower_mapperpy) |
| `control_modes.yaml` | [03_control.md](03_control.md#control_modesyaml) |
| `leader_to_follower.example.yaml` | [03_control.md](03_control.md#leader_to_followerexampleyaml) |

### モデル、MoveIt、操作、API、ツール、起動

| 対象 | 解説 |
|---|---|
| `arm.urdf.xacro`, `arm_ros2_control.xacro` | [04_description_and_moveit.md](04_description_and_moveit.md) |
| description／MoveItのYAML、SRDF、RViz | [04_description_and_moveit.md](04_description_and_moveit.md) |
| `keyboard_servo.py`, `gamepad_servo.py` | [05_teleop_api_tools.md](05_teleop_api_tools.md) |
| `simulation_visualizer.py` | [05_teleop_api_tools.md](05_teleop_api_tools.md#simulation_visualizerpy) |
| `dynamixel_arm_api/client.py`, `types.py` | [05_teleop_api_tools.md](05_teleop_api_tools.md) |
| `scan_bus.py`, `inspect_config.py` | [05_teleop_api_tools.md](05_teleop_api_tools.md) |
| 全`*.launch.py`（`keyboard_simulator.launch.py`を含む） | [06_launch_and_build.md](06_launch_and_build.md) |
| 全`setup.py`, `setup.cfg`, `package.xml`, `CMakeLists.txt` | [06_launch_and_build.md](06_launch_and_build.md) |

## `__init__.py`と`resource/`ファイル

各Pythonパッケージの`__init__.py`は、そのディレクトリをPythonパッケージとして認識させます。`dynamixel_arm_core/__init__.py`や`dynamixel_arm_api/__init__.py`では、利用者が内部ファイル名を意識せず主要クラスをimportできるよう、公開APIを再exportしています。空またはコメントだけの`__init__.py`には実行処理はありません。

各`resource/<package_name>`は中身が空のマーカーファイルです。`setup.py`がこれをament resource indexへインストールし、ROS 2がPythonパッケージを発見できるようにします。空であることが正常です。

`meshes/README.md`は、将来CADから出力したSTL／DAEなどを置く場所を示すプレースホルダです。現状のURDFは単純な円柱と箱を使うため、メッシュ読込処理はありません。
