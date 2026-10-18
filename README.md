# Dynamixel 6軸ロボットアーム 基礎制御

XM430/XM540を用いた6軸アーム＋1軸グリッパの基礎制御を、LeRobot/VLAプロジェクトから分離して再利用するためのROS 2ワークスペースです。

Dynamixel通信、リーダー・フォロワー、状態取得、外部APIはMoveItに依存しません。経路計画やキーボード／ゲームパッド操作が必要な運転時だけMoveIt 2を追加します。

> **重要:** 現在のモータID、原点、回転方向、可動域、リンク寸法、質量、慣性は例または仮値です。実機接続前に必ず校正してください。このソースはまだ実機でのビルド・動作検証を行っていません。物理非常停止とモータ電源遮断手段を別途用意してください。

## 1. 全体構成

まず最小限の設定で実機の通信・1軸動作だけを確認したい場合は、[最小設定で実機を確認する](docs/first_hardware_check.md)を参照してください。専用の`motor_check.example.yaml`と`check_motor`で、URDFやMoveItを設定する前に状態読出しと微小動作を試せます。

事前定義した関節角度の目標点を順番に動かす場合は、[PTP動作](docs/ptp.md)を参照してください。`ptp`はMoveIt不要で、計画表示、速度制限付き移動、到達判定、保持軸監視、JSON記録に対応します。

```text
LeRobot / VLA（別ワークスペース）
        │  dynamixel_arm_api / ROS 2 topics
        ▼
  mode_manager ───── 制御権、モード、FAULT、リース
        │
        ▼
  command_router ─── 指令元を1つだけ選択
    ▲    ▲    ▲
    │    │    └──── LeRobot / Replay / Calibration
    │    └───────── MoveIt / ros2_control
    └────────────── Leader follower
        │
        ▼
  motor_io_node ── DynamixelBus ── Transport ── XM430 / XM540 × 7
        または
  joint_command_simulator ── 速度制限付き模擬状態 ── TF / RViz2
```

### 1.1 ROS 2ノードグラフ（トピック通信）

次の図は、各launchを組み合わせたときに使用する主要なpublish/subscribe経路をまとめたものです。矢印の向きがメッセージの流れ、ラベルが`トピック名（メッセージ型）`を表します。1回の起動ですべての入力系を同時に使用するわけではなく、`command_router`が現在の制御モードに対応する指令だけを選択します。

```mermaid
flowchart TB
    subgraph input["指令・外部入力ノード"]
        direction LR
        joy(["/joy_node"])
        gamepad(["/gamepad_servo"])
        keyboard(["/keyboard_servo"])
        arm_client(["/follower/external_arm_client<br/>ArmClient / LeRobot"])
        replay(["Replay publisher"])
        calibration(["Calibration publisher"])
    end

    subgraph leader["/leader 名前空間"]
        direction LR
        leader_motor(["/leader/motor_io<br/>Torque OFF"])
        leader_rsp(["/leader/robot_state_publisher<br/>publish_tf:=true のとき"])
    end

    mapper(["/leader_follower_mapper"])

    subgraph moveit["MoveIt / 手動操作"]
        direction LR
        servo(["/servo_node"])
        move_group(["/move_group"])
    end

    subgraph follower["/follower 名前空間"]
        direction TB
        mode(["/follower/mode_manager"])
        router(["/follower/command_router"])

        subgraph ros2_control["ros2_control"]
            direction LR
            controller_manager(["/follower/controller_manager"])
            jsb(["/follower/joint_state_broadcaster"])
            arm_controller(["/follower/arm_controller"])
            gripper_controller(["/follower/gripper_controller"])
        end

        motor(["/follower/motor_io<br/>実機またはFakeTransport"])
        simulator(["/follower/joint_command_simulator<br/>use_simulator:=true のとき"])
        follower_rsp(["/follower/robot_state_publisher<br/>display.launch.pyでは /robot_state_publisher"])
    end

    subgraph monitor["状態監視・可視化ノード"]
        direction LR
        visualizer(["/simulation_visualizer<br/>簡易シミュレータ時"])
        rviz(["/rviz2"])
        diagnostics(["diagnostic tools"])
    end

    joy -->|"/joy<br/>sensor_msgs/Joy"| gamepad
    keyboard -->|"/servo_node/delta_twist_cmds<br/>geometry_msgs/TwistStamped"| servo
    keyboard -->|"/servo_node/delta_joint_cmds<br/>control_msgs/JointJog"| servo
    gamepad -->|"/servo_node/delta_twist_cmds<br/>geometry_msgs/TwistStamped"| servo
    gamepad -->|"/servo_node/delta_joint_cmds<br/>control_msgs/JointJog"| servo
    gamepad -->|"/leader/deadman<br/>std_msgs/Bool"| mapper

    leader_motor -->|"/leader/joint_states<br/>sensor_msgs/JointState"| mapper
    leader_motor -->|"/leader/joint_states<br/>sensor_msgs/JointState"| leader_rsp
    mapper -->|"/follower/commands/leader<br/>sensor_msgs/JointState"| router

    arm_client -->|"/follower/commands/lerobot<br/>sensor_msgs/JointState"| router
    arm_client -->|"/follower/control_heartbeat<br/>std_msgs/String"| mode
    replay -->|"/follower/commands/replay<br/>sensor_msgs/JointState"| router
    calibration -->|"/follower/commands/calibration<br/>sensor_msgs/JointState"| router
    mode -->|"/follower/control_mode<br/>std_msgs/String"| router
    mode -->|"/follower/arm_status<br/>dynamixel_arm_interfaces/ArmStatus"| arm_client

    servo -->|"/follower/arm_controller/joint_trajectory<br/>trajectory_msgs/JointTrajectory"| arm_controller
    arm_controller -.->|"position command interface"| controller_manager
    gripper_controller -.->|"position command interface"| controller_manager
    controller_manager -.->|"state interfaces"| jsb
    controller_manager -->|"/follower/commands/ros2_control<br/>sensor_msgs/JointState"| router

    router -->|"/follower/hardware/joint_commands<br/>sensor_msgs/JointState"| motor
    router -->|"/follower/hardware/joint_commands<br/>sensor_msgs/JointState"| simulator
    motor -->|"/follower/hardware/joint_states<br/>sensor_msgs/JointState"| controller_manager
    simulator -->|"/follower/hardware/joint_states<br/>sensor_msgs/JointState"| controller_manager
    motor -->|"/follower/hardware/joint_states<br/>HOLD用の現在値"| router
    simulator -->|"/follower/hardware/joint_states<br/>HOLD用の現在値"| router

    jsb -->|"/follower/joint_states<br/>sensor_msgs/JointState"| servo
    jsb -->|"/follower/joint_states<br/>sensor_msgs/JointState"| move_group
    jsb -->|"/follower/joint_states<br/>sensor_msgs/JointState"| mapper
    jsb -->|"/follower/joint_states<br/>sensor_msgs/JointState"| arm_client
    jsb -->|"/follower/joint_states<br/>sensor_msgs/JointState"| follower_rsp

    motor -->|"/follower/applied_joint_command<br/>sensor_msgs/JointState"| visualizer
    simulator -->|"/follower/applied_joint_command<br/>sensor_msgs/JointState"| visualizer
    keyboard -->|"/servo_node/delta_twist_cmds"| visualizer
    gamepad -->|"/servo_node/delta_twist_cmds"| visualizer
    follower_rsp -->|"/tf, /tf_static"| visualizer
    follower_rsp -->|"/tf, /tf_static"| servo
    follower_rsp -->|"/tf, /tf_static"| move_group
    follower_rsp -->|"/tf, /tf_static"| rviz
    leader_rsp -->|"/tf, /tf_static<br/>leader_接頭辞付きフレーム"| rviz
    visualizer -->|"/follower/simulator/markers<br/>visualization_msgs/MarkerArray"| rviz
    motor -->|"/follower/diagnostics<br/>diagnostic_msgs/DiagnosticArray"| diagnostics

    classDef driver fill:#fff3cd,stroke:#9a6700,color:#24292f;
    classDef optional fill:#f6f8fa,stroke:#6e7781,stroke-dasharray:5 5,color:#24292f;
    classDef safety fill:#ffebe9,stroke:#cf222e,color:#24292f;
    class motor,leader_motor driver;
    class simulator,visualizer,rviz,leader_rsp,replay,calibration optional;
    class mode,router safety;
```

`/follower/motor_io`と`/follower/joint_command_simulator`は同時には起動しません。前者の`use_fake_transport:=true`はROS上の通信経路を変えず、Dynamixel通信部分だけをメモリ上のFakeTransportへ置き換えます。後者は`use_simulator:=true`で実機ノードそのものを置き換え、速度制限付きの模擬状態を生成します。また、`leader_follower.launch.py`はデッドマンのpublisherを起動しないため、既定の`require_deadman:=true`で使用するときは`gamepad_servo`などから`/leader/deadman`を配信してください。

### 1.2 サービス・アクション通信

トピック以外の主要な要求／応答経路は次のとおりです。破線はservice（spawnerの経路は起動時のみ）、太線はactionを表します。

```mermaid
flowchart LR
    arm_client(["/follower/external_arm_client<br/>ArmClient / LeRobot"])
    operator(["ROS CLI / 任意の外部クライアント"])
    mode(["/follower/mode_manager"])
    servo_cli(["ROS CLI<br/>auto_start_servo"])
    servo(["/servo_node"])
    motion_client(["RViz2 / MoveItクライアント"])
    move_group(["/move_group"])
    arm_controller(["/follower/arm_controller"])
    gripper_controller(["/follower/gripper_controller"])
    spawners(["spawner × 3<br/>起動完了後に終了"])
    controller_manager(["/follower/controller_manager"])

    arm_client -.->|"/follower/acquire_control<br/>/follower/release_control<br/>/follower/stop<br/>/follower/recover"| mode
    operator -.->|"左記4 service<br/>＋ /follower/set_control_mode"| mode
    servo_cli -.->|"/servo_node/switch_command_type<br/>moveit_msgs/srv/ServoCommandType"| servo
    motion_client ==>|"/move_action など<br/>MoveIt標準action/service"| move_group
    move_group ==>|"/follower/arm_controller/<br/>follow_joint_trajectory"| arm_controller
    move_group ==>|"/follower/gripper_controller/<br/>gripper_cmd"| gripper_controller
    spawners -.->|"load / configure / switch controller service群"| controller_manager

    classDef service fill:#ddf4ff,stroke:#0969da,color:#24292f;
    classDef action fill:#dafbe1,stroke:#1a7f37,color:#24292f;
    class mode,servo,controller_manager service;
    class move_group,arm_controller,gripper_controller action;
```

図はこのリポジトリが明示的に定義・設定している制御経路を対象としています。各ノードにROS 2が自動生成するparameter service、`/rosout`、DDS discovery、およびMoveIt／ros2_control内部の補助トピックは省略しています。トピック、型、制御モードの一覧は「[23. 主なROSインターフェース](#23-主なrosインターフェース)」も参照してください。

## 2. ディレクトリ構成

```text
.
├── README.md
├── docs/
│   ├── architecture.md
│   ├── interfaces.md
│   └── safety.md
├── arm_CAD/
└── src/
    ├── dynamixel_arm_core/
    ├── dynamixel_arm_driver/
    ├── dynamixel_arm_interfaces/
    ├── dynamixel_arm_control/
    ├── dynamixel_arm_description/
    ├── dynamixel_arm_moveit_config/
    ├── dynamixel_arm_teleop/
    ├── dynamixel_arm_api/
    ├── dynamixel_arm_bringup/
    └── dynamixel_arm_tools/
```

### 2.1 `dynamixel_arm_core`

ROSに依存しない最下層のPythonライブラリです。別のミドルウェアや単体Pythonプログラムからも再利用できます。

| ファイル | 役割 |
|---|---|
| `exceptions.py` | 設定、通信、デバイス不一致、安全違反の例外 |
| `types.py` | 1関節およびアーム全体の状態を表すデータ型 |
| `control_table.py` | XM430/XM540共通のControl Tableアドレス、長さ、単位 |
| `configuration.py` | YAML読込み、型変換、ID重複などの検査 |
| `joint_converter.py` | エンコーダ生値と関節角度radの相互変換、可動域制限 |
| `transport/base.py` | 通信バックエンド共通インターフェース |
| `transport/fake.py` | 実機なしで使用するメモリ上の通信実装 |
| `transport/dynamixel_sdk.py` | 公式Dynamixel SDKによるRead/Write、Sync Read/Write |
| `bus.py` | 7モータを1台のアームとして扱う高水準API |

`bus.py`ではモデル番号確認、Torque ON/OFF、Bus Watchdog、状態同期読出し、位置同期書込み、リーダーへの書込み禁止を行います。

### 2.2 `dynamixel_arm_driver`

実機使用時は`motor_io_node.py`がシリアルポートを排他的に所有し、`DynamixelBus`とROS 2を接続します。実機なし確認では`joint_command_simulator.py`へ差し替え、同じ最終指令トピックから模擬関節状態を生成します。

主な処理は以下です。

- 実関節状態を`JointState`として配信
- 指令値の有限値・関節名・変化量を検査
- 指令途絶時に現在位置保持へ移行
- 接続時に現在角を目標値へ設定してからTorque ON
- リーダー設定ではTorque OFFを強制
- 電流、温度、電圧、ハードウェアエラーをdiagnosticsへ配信

`joint_command_simulator.py`は動力学を持たない簡易シミュレータです。関節範囲を適用した目標へ、設定上の速度上限に従って現在角を近づけます。MoveIt、ros2_control、CommandRouter、TF、RViz2の結合確認に使用します。

### 2.3 `dynamixel_arm_interfaces`

独自のROS 2インターフェースです。

| ファイル | 役割 |
|---|---|
| `msg/ArmStatus.msg` | 制御モード、所有者、準備状態、故障状態 |
| `srv/AcquireControl.srv` | 期限付き制御権を取得 |
| `srv/ReleaseControl.srv` | 制御権を返却してHOLDへ移行 |
| `srv/SetControlMode.srv` | 所有中の制御モードを変更 |
| `srv/Stop.srv` | ソフトウェア停止してFAULTへ移行 |
| `srv/Recover.srv` | 原因除去後にFAULTからHOLDへ復旧 |

### 2.4 `dynamixel_arm_control`

複数の指令元が同時にモータを操作しないための層です。

| ファイル | 役割 |
|---|---|
| `mode_manager.py` | モード、制御所有者、リース、生存通知、FAULTを管理 |
| `command_router.py` | 現在モードで許可された指令だけを実機へ転送 |
| `leader_follower_mapper.py` | Torque OFFリーダーの角度をフォロワー指令へ変換 |
| `config/leader_to_follower.example.yaml` | 関節対応、方向、倍率、オフセットの例 |
| `config/control_modes.yaml` | 制御モード対応表。現在は説明用で、実行時には自動読込みされない |

利用可能なモードは`HOLD`、`LEADER_FOLLOWER`、`MOVEIT_SERVO`、`MOVEIT_PLAN`、`LEROBOT`、`REPLAY`、`CALIBRATION`、`FAULT`です。

### 2.5 `dynamixel_arm_description`

ロボットの形状とros2_control接続を定義します。

| ファイル | 役割 |
|---|---|
| `urdf/arm.urdf.xacro` | 6軸＋グリッパのリンク、関節、衝突形状、慣性 |
| `urdf/arm_ros2_control.xacro` | topic-based ros2_control hardware定義 |
| `config/controllers.yaml` | JointState、軌道、グリッパコントローラ |
| `config/joint_limits.yaml` | 関節制限の参照値。現在のlaunchからは自動読込みされない |
| `launch/display.launch.py` | MoveItなしでrobot_state_publisherとRViz2を起動 |
| `rviz/follower.rviz` | RViz2表示設定 |
| `meshes/` | 将来CADから出力する表示・衝突メッシュの配置先 |

現在のURDFは基本形状による仮モデルです。MoveItを安全に使う前にCAD実測値へ置き換えてください。

### 2.6 `dynamixel_arm_moveit_config`

MoveIt 2を使用する場合だけ必要になる設定です。

| ファイル | 役割 |
|---|---|
| `config/arm.srdf` | MoveItグループ、ホーム姿勢、衝突除外 |
| `config/kinematics.yaml` | KDL逆運動学ソルバ |
| `config/joint_limits.yaml` | MoveIt側の速度・加速度制限 |
| `config/ompl_planning.yaml` | OMPL経路計画設定 |
| `config/moveit_controllers.yaml` | MoveItとros2_control actionの対応 |
| `config/servo.yaml` | MoveIt Servo、衝突・特異点監視、入出力トピック |
| `launch/move_group.launch.py` | 経路計画サーバー起動 |
| `launch/servo.launch.py` | MoveIt Servo起動 |

### 2.7 `dynamixel_arm_teleop`

手動入力をMoveIt Servoの標準メッセージへ変換します。

| ファイル | 役割 |
|---|---|
| `keyboard_servo.py` | キー入力を`TwistStamped`または`JointJog`へ変換 |
| `gamepad_servo.py` | DualShock 4等の`Joy`をServo指令へ変換 |
| `config/keyboard.yaml` | キーボード速度、トピック、タイムアウト |
| `config/dualshock4.yaml` | ボタン、軸、デッドゾーン、速度 |

ゲームパッドのデッドマン状態は`/leader/deadman`にも配信され、リーダー・フォロワーのクラッチとして利用できます。

### 2.8 `dynamixel_arm_api`

LeRobotなど、別プロジェクトへ公開するMoveIt非依存のPython APIです。

| ファイル | 役割 |
|---|---|
| `types.py` | ROSメッセージを外へ漏らさない観測・状態データ型 |
| `client.py` | 制御権、観測、関節指令、停止、復旧を行う`ArmClient` |

外部プロジェクトは原則としてこのパッケージだけに依存させます。

### 2.9 `dynamixel_arm_bringup`

実機設定例と、目的別のlaunchファイルです。

| ファイル | 役割 |
|---|---|
| `config/follower.example.yaml` | フォロワーの通信・関節・安全設定例 |
| `config/leader.example.yaml` | 読取専用リーダーの設定例 |
| `config/simulator.yaml` | 簡易シミュレータの初期姿勢・更新周期設定 |
| `launch/follower.launch.py` | フォロワー、制御管理、ros2_control、TF |
| `launch/leader.launch.py` | リーダーをTorque OFFで起動 |
| `launch/leader_follower.launch.py` | リーダー追従による直接教示 |
| `launch/keyboard_servo.launch.py` | フォロワー＋MoveIt Servo＋キーボード |
| `launch/keyboard_simulator.launch.py` | 実機なしキーボード操作＋MoveIt Servo＋RViz2 |
| `launch/gamepad_servo.launch.py` | フォロワー＋MoveIt Servo＋ゲームパッド |
| `launch/lerobot_ready.launch.py` | LeRobot収録用にリーダーとフォロワーを起動 |

まとめlaunchの一部は標準の`*.example.yaml`を使います。実機の初回起動では、後述のように校正済み設定を指定して個別に起動してください。

### 2.10 `dynamixel_arm_tools`

| ファイル | 役割 |
|---|---|
| `scan_bus.py` | Torqueへ触れず、IDとモデル番号を探索 |
| `inspect_config.py` | 実機へ接続せずYAML設定を読込み・表示 |
| `check_motor.py` | URDF不要で指定した1軸の状態読出し・計画確認・微小動作 |
| `simulation_visualizer.py` | 手先、軌跡、速度矢印、関節指令値をRViz Marker化 |

### 2.11 `docs`

- `architecture.md`: 依存方向、制御モード、拡張点
- `interfaces.md`: ROSトピック、サービス、モード対応
- `safety.md`: 初回接続順序、安全機能、別途必要な設備
- `simulation.md`: 実機なしキーボード可視化の起動・表示・診断方法
- `source_code_guide/`: 全プログラムを処理ブロック単位で説明する資料

## Launchファイル詳細

利用可能なlaunchと用途は以下のとおりです。

| パッケージ／launch | 主な用途 | 公開引数 |
|---|---|---|
| `dynamixel_arm_bringup/follower.launch.py` | フォロワー実機または簡易シミュレータとros2_controlを起動 | あり |
| `dynamixel_arm_bringup/leader.launch.py` | Torque OFFリーダーを起動 | あり |
| `dynamixel_arm_bringup/leader_follower.launch.py` | リーダーからフォロワーへの直接教示 | あり |
| `dynamixel_arm_bringup/keyboard_servo.launch.py` | MoveIt Servoとキーボードを一括起動 | なし |
| `dynamixel_arm_bringup/keyboard_simulator.launch.py` | 実機なしでキーボード指令をRViz2表示 | あり |
| `dynamixel_arm_bringup/gamepad_servo.launch.py` | MoveIt ServoとDualShock 4を一括起動 | なし |
| `dynamixel_arm_bringup/lerobot_ready.launch.py` | LeRobot収録用に2台のアームを起動 | なし |
| `dynamixel_arm_description/display.launch.py` | MoveItなしのRViz2表示 | あり |
| `dynamixel_arm_moveit_config/move_group.launch.py` | MoveIt経路計画サーバーだけを起動 | なし |
| `dynamixel_arm_moveit_config/servo.launch.py` | MoveIt Servoノードだけを起動 | なし |

公開されている引数は、ビルド後に次のコマンドでも確認できます。

```bash
ros2 launch <パッケージ名> <launchファイル名> --show-args
```

ファイルパスを指定する引数には、原則として絶対パスを渡してください。真偽値は`true`または`false`で指定します。

### `follower.launch.py`

フォロワー用Dynamixelドライバまたは簡易シミュレータ、制御モード管理、指令ルーター、ros2_control、TF配信、各コントローラをまとめて起動します。

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  config_file:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  use_fake_transport:=false \
  initial_mode:=HOLD
```

#### 起動する主要ノード

- `/follower/motor_io`: Dynamixel実機入出力
- `/follower/joint_command_simulator`: `use_simulator=true`時の模擬関節入出力
- `/follower/mode_manager`: 制御モードと制御権管理
- `/follower/command_router`: 指令元選択
- `/follower/controller_manager`: ros2_control
- `/follower/robot_state_publisher`: URDFからTFを配信
- `joint_state_broadcaster`、`arm_controller`、`gripper_controller`のspawner

#### 引数

| 引数 | 型 | 既定値 | 説明 |
|---|---|---|---|
| `config_file` | path | パッケージ内の`follower.example.yaml` | フォロワー通信・関節設定。実機では校正済みファイルを必ず指定する |
| `use_fake_transport` | bool | `false` | `true`ならシリアルポートを開かずFakeTransportを使う |
| `use_simulator` | bool | `false` | `true`なら`motor_io_node`を起動せず、指令追従型の簡易シミュレータを使う |
| `simulator_config_file` | path | パッケージ内の`simulator.yaml` | 初期姿勢、更新周期、最大時間刻みを記載したROSパラメータYAML |
| `simulator_speed_scale` | float | `1.0` | 簡易シミュレータでYAMLの速度上限へ掛ける倍率 |
| `initial_mode` | string | `HOLD` | 起動時制御モード。`HOLD`、`MOVEIT_SERVO`、`MOVEIT_PLAN`など |

#### 主な接続

- 実機状態入力: `/follower/hardware/joint_states`
- ros2_control標準状態: `/follower/joint_states`
- ルーター出力: `/follower/hardware/joint_commands`
- ros2_control指令: `/follower/commands/ros2_control`
- controller manager: `/follower/controller_manager`

### `leader.launch.py`

手で直接動かすリーダーアームを、読取専用・Torque OFFで起動します。`read_only: true`の設定ファイルを使用してください。

```bash
ros2 launch dynamixel_arm_bringup leader.launch.py \
  config_file:=$HOME/dynamixel_arm_ws/runtime_config/leader.yaml \
  use_fake_transport:=false \
  publish_tf:=true
```

#### 引数

| 引数 | 型 | 既定値 | 説明 |
|---|---|---|---|
| `config_file` | path | パッケージ内の`leader.example.yaml` | リーダー通信・関節設定 |
| `use_fake_transport` | bool | `false` | `true`ならFakeTransportを使用 |
| `publish_tf` | bool | `false` | `true`なら`leader_`接頭辞付きリンクのTFも配信 |

#### 主な接続

- 関節状態: `/leader/joint_states`
- TF配信時のリンク名: `leader_base_link`、`leader_link_1`など
- 位置指令購読は作成しない

### `leader_follower.launch.py`

フォロワーを`LEADER_FOLLOWER`モードで、リーダーをTorque OFFで起動し、`leader_follower_mapper`で両者を接続します。

```bash
ros2 launch dynamixel_arm_bringup leader_follower.launch.py \
  follower_config:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  leader_config:=$HOME/dynamixel_arm_ws/runtime_config/leader.yaml \
  mapping_file:=$HOME/dynamixel_arm_ws/runtime_config/leader_to_follower.yaml \
  require_deadman:=true
```

#### 引数

| 引数 | 型 | 既定値 | 説明 |
|---|---|---|---|
| `follower_config` | path | `follower.example.yaml` | フォロワー設定 |
| `leader_config` | path | `leader.example.yaml` | リーダー設定 |
| `mapping_file` | path | `leader_to_follower.example.yaml` | 関節対応、方向、倍率、固定オフセット |
| `require_deadman` | bool | `true` | `true`ならデッドマン有効時だけ追従指令を発行 |

#### 主な接続

- リーダー入力: `/leader/joint_states`
- フォロワー状態: `/follower/joint_states`
- 追従指令: `/follower/commands/leader`
- デッドマン: `/leader/deadman`

`require_deadman:=false`は、アームを支持した低速の机上確認に限って使用してください。このlaunchはFakeTransport引数を公開していません。Fakeで組合せ確認する場合は、各ノードを個別起動するかlaunchを拡張してください。

### `keyboard_servo.launch.py`

以下を一括起動します。

- `follower.launch.py`（`initial_mode=MOVEIT_SERVO`）
- `move_group.launch.py`
- `servo.launch.py`
- `keyboard_servo`

```bash
ros2 launch dynamixel_arm_bringup keyboard_servo.launch.py
```

公開引数はありません。フォロワーは既定の`follower.example.yaml`を使用するため、校正済み設定を使う実機では「MoveIt Servo＋キーボード」節の分割起動を推奨します。

また、このlaunchはServoの計算ノードを起動しますが、Servo動作開始サービスは呼びません。起動後に別ターミナルで実行します。

```bash
ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"
```

キーボード入力先は`/servo_node/delta_twist_cmds`および`/servo_node/delta_joint_cmds`です。

### `keyboard_simulator.launch.py`

Dynamixelへ接続せず、キーボード、MoveIt Servo、ros2_control、CommandRouter、簡易関節シミュレータ、TF、補助Marker、RViz2を一括起動します。Servo開始サービスも既定で自動的に呼びます。

```bash
ros2 launch dynamixel_arm_bringup keyboard_simulator.launch.py
```

#### 引数

| 引数 | 型 | 既定値 | 説明 |
|---|---|---|---|
| `config_file` | path | `follower.example.yaml` | 関節名、可動域、速度上限を読む設定 |
| `use_rviz` | bool | `true` | RViz2を起動する |
| `start_keyboard` | bool | `true` | launch内でキーボードノードを起動する |
| `auto_start_servo` | bool | `true` | `/servo_node/switch_command_type`を自動的に呼ぶ |
| `simulator_config_file` | path | `simulator.yaml` | 初期姿勢、更新周期などのシミュレータ設定 |
| `simulator_speed_scale` | float | `1.0` | 模擬関節速度の倍率 |

端末からlaunch配下へキー入力が渡らない場合は、次のように起動します。

```bash
ros2 launch dynamixel_arm_bringup keyboard_simulator.launch.py start_keyboard:=false
```

その後、別の操作用ターミナルで`keyboard_servo`を起動してください。RViz2ではRobotModelと全TF軸に加え、緑の手先球、青の軌跡、赤／紫の速度指令矢印、関節目標値を表示します。詳細は[`docs/simulation.md`](docs/simulation.md)を参照してください。

### `gamepad_servo.launch.py`

以下を一括起動します。

- `follower.launch.py`（`initial_mode=MOVEIT_SERVO`）
- `move_group.launch.py`
- `servo.launch.py`
- `joy/joy_node`
- `gamepad_servo`

```bash
ros2 launch dynamixel_arm_bringup gamepad_servo.launch.py
```

公開引数はありません。ゲームパッド設定は`dynamixel_arm_teleop/config/dualshock4.yaml`から読み込みます。フォロワーは既定の`follower.example.yaml`を使用するため、実機では校正済みフォロワーを個別起動する方法を推奨します。

このlaunchでも、起動後にServo開始サービスを呼ぶ必要があります。

```bash
ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"
```

### `lerobot_ready.launch.py`

フォロワーを`HOLD`モードで起動し、Torque OFFのリーダーも同時に起動します。リーダー・フォロワー変換ノードは起動せず、LeRobot側がリーダー観測、フォロワー観測、フォロワーactionを収録する構成です。

```bash
ros2 launch dynamixel_arm_bringup lerobot_ready.launch.py
```

公開引数はありません。リーダーとフォロワーは既定のexample設定を使用します。実機では、校正済み設定を指定して`follower.launch.py`と`leader.launch.py`を別々に起動してください。

LeRobot側は`ArmClient.acquire_control()`を呼ぶと、フォロワーを`LEROBOT`モードへ切り替えて制御権を取得します。

### `display.launch.py`

MoveItを使わず、URDF、関節状態、robot_state_publisher、RViz2だけでアーム姿勢を表示します。モータドライバは起動しません。

```bash
ros2 launch dynamixel_arm_description display.launch.py \
  use_rviz:=true \
  joint_states_topic:=/follower/joint_states
```

#### 引数

| 引数 | 型 | 既定値 | 説明 |
|---|---|---|---|
| `use_rviz` | bool | `true` | `false`ならRViz2を起動せずTF配信だけ行う |
| `joint_states_topic` | topic | `/follower/joint_states` | robot_state_publisherへ渡す関節状態トピック |
| `use_joint_state_publisher` | bool | `false` | 表示確認用に全関節0 radの模擬状態を配信する |

状態の送信元として、`follower.launch.py`または同じ形式の`JointState`配信ノードが別途必要です。

実機を接続せずモデル全体を確認する場合は、次のように模擬状態を有効にします。同じトピックに実機の状態を配信している場合は無効のままにしてください。

```bash
ros2 launch dynamixel_arm_description display.launch.py \
  use_joint_state_publisher:=true
```

関節状態が届かないと可動関節のTFが生成されず、リンクが欠けて見えます。現在の表示形状は円柱と箱による仮モデルで、全関節0 radでは円柱が縦に並びます。

### `move_group.launch.py`

MoveItの経路計画・実行サーバー`move_group`だけを起動します。

```bash
ros2 launch dynamixel_arm_moveit_config move_group.launch.py
```

公開引数はありません。以下を読み込みます。

- `arm.urdf.xacro`
- `arm.srdf`
- `kinematics.yaml`
- `moveit_controllers.yaml`
- `ompl_planning.yaml`

関節状態は`/follower/joint_states`から取得します。Dynamixelドライバ、ros2_control、RViz2は起動しないため、用途に応じて別途起動してください。

### `servo.launch.py`

MoveIt Servoの`servo_node`だけを起動します。

```bash
ros2 launch dynamixel_arm_moveit_config servo.launch.py
```

公開引数はありません。`config/servo.yaml`を読み込み、関節状態を`/follower/joint_states`から取得します。主な入出力は以下です。

- Cartesian入力: `/servo_node/delta_twist_cmds`
- 関節入力: `/servo_node/delta_joint_cmds`
- 軌道出力: `/follower/arm_controller/joint_trajectory`
- 状態出力: `/servo_node/status`

このlaunchだけでは実機は動きません。フォロワー、ros2_control、通常は`move_group`、入力ノードを別途起動し、最後にServoを開始します。

```bash
ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"
```

## 設定ファイル・パラメータ完全ガイド

この節では、人が実機ごと・運用ごとに決める必要がある設定をまとめます。最初に調整する順番は次のとおりです。

1. Dynamixel本体のID、baudrate、Operating Mode
2. `follower.yaml`と`leader.yaml`
3. `leader_to_follower.yaml`
4. `arm.urdf.xacro`
5. ros2_controlとMoveItの関節制限
6. MoveItのSRDF、運動学、衝突設定
7. キーボード／ゲームパッド設定
8. 必要に応じてROSノードパラメータ、名前空間、DDS設定

### 設定ファイルを置く場所

パッケージ内の`*.example.yaml`は構造例です。実機値はワークスペース直下の`runtime_config`などへコピーし、launch引数で明示します。

```bash
mkdir -p ~/dynamixel_arm_ws/runtime_config

cp src/dynamixel_arm_bringup/config/follower.example.yaml \
  runtime_config/follower.yaml
cp src/dynamixel_arm_bringup/config/leader.example.yaml \
  runtime_config/leader.yaml
cp src/dynamixel_arm_control/config/leader_to_follower.example.yaml \
  runtime_config/leader_to_follower.yaml
```

`runtime_config`内のファイルは、絶対パスで指定するため再ビルド不要です。変更後は対象ノードを再起動してください。

### フォロワー／リーダー設定YAMLの全体形式

`follower.yaml`と`leader.yaml`は同じスキーマです。

```yaml
arm:
  name: follower
  role: follower
  read_only: false
  torque_on_activate: false
  bus_watchdog_ms: 200

bus:
  port: /dev/ttyUSB0
  baudrate: 3000000
  protocol_version: 2.0
  read_timeout_ms: 20

joints:
  - name: joint_1
    id: 1
    model: XM540
    expected_model_number: null
    direction: 1
    zero_position_raw: 2048
    gear_ratio: 1.0
    lower_limit_deg: -180.0
    upper_limit_deg: 180.0
    velocity_limit: 0.7
    max_command_step: 0.04
    effort_per_ampere: 1.0
```

`joints`には次の7関節を記載します。関節名はROS、URDF、MoveIt、LeRobot間の契約なので、原則変更しません。

```text
joint_1
joint_2
joint_3
joint_4
joint_5
joint_6
gripper_joint
```

#### `arm`セクション

| キー | 必須 | 型・単位 | 既定値 | 説明 |
|---|---:|---|---|---|
| `name` | 必須 | string | なし | diagnosticsなどで使用するアーム識別名 |
| `role` | 任意 | `leader` / `follower` / `mock` | `follower` | アームの役割 |
| `read_only` | 任意 | bool | `role == leader`なら`true` | `true`ではTorque ONと位置書込みを拒否 |
| `torque_on_activate` | 任意 | bool | `false` | 接続後、現在角を目標へコピーしてからTorque ONするか |
| `bus_watchdog_ms` | 任意 | ms | `200` | Dynamixel Bus Watchdog。`0`以下で設定しない |

リーダーは必ず次の組合せにします。

```yaml
role: leader
read_only: true
torque_on_activate: false
bus_watchdog_ms: 0
```

`read_only: true`と`torque_on_activate: true`を同時に指定すると、設定エラーになります。

Bus WatchdogはXシリーズの20 ms単位へ切り上げて設定され、実装上1～127の範囲へ制限されます。したがって、有効時の実際の範囲は20～2540 msです。これは物理非常停止ではありません。

#### `bus`セクション

| キー | 必須 | 型・単位 | 既定値 | 説明・決め方 |
|---|---:|---|---|---|
| `port` | 必須 | string | なし | Linuxなら`/dev/ttyUSB0`、Windowsなら`COM3`など |
| `baudrate` | 必須 | bit/s | なし | 全モータと同じ値。例は`3000000` |
| `protocol_version` | 任意 | number | `2.0` | XM430/XM540では通常`2.0` |
| `read_timeout_ms` | 任意 | ms | `20` | 将来の通信タイムアウト用。現実装では読込みのみでTransportへ未適用 |

ポートは接続順で変わることがあります。確認コマンドは以下です。

```bash
ls -l /dev/ttyUSB* /dev/ttyACM* 2>/dev/null
udevadm info --query=property --name=/dev/ttyUSB0
```

安定した運用では、USB変換器のvendor/product/serialに基づくudevルールを作り、`/dev/dynamixel_follower`などの固定シンボリックリンクを`port`へ指定します。

#### `joints`セクション

| キー | 必須 | 型・単位 | 既定値 | 説明・制約 |
|---|---:|---|---|---|
| `name` | 必須 | string | なし | 重複不可。標準の7関節名を使用 |
| `id` | 必須 | integer | なし | 同一バス内で重複不可。0～252の実機ID |
| `model` | 必須 | string | なし | 人が読むための型式名。例:`XM430`、`XM540` |
| `expected_model_number` | 任意 | integer / `null` | `null` | 接続時にControl Tableのモデル番号と照合 |
| `direction` | 必須 | `1` / `-1` | なし | 実機正方向とロボット関節正方向の対応 |
| `zero_position_raw` | 任意 | encoder count | `2048` | 関節角度0 radに対応するPresent Position生値 |
| `gear_ratio` | 任意 | 正のnumber | `1.0` | モータ角／出力関節角。外部減速なしなら1.0 |
| `lower_limit_deg` | 条件付き必須 | deg | なし | 推奨形式のソフトウェア下限。`upper_limit_deg`未満 |
| `upper_limit_deg` | 条件付き必須 | deg | なし | 推奨形式のソフトウェア上限 |
| `lower_limit` | 条件付き必須 | rad | なし | 従来形式のソフトウェア下限。deg形式と混在不可 |
| `upper_limit` | 条件付き必須 | rad | なし | 従来形式のソフトウェア上限。deg形式と混在不可 |
| `velocity_limit` | 必須 | rad/s | なし | 指令変化量制限に使用する最大速度 |
| `max_command_step` | 任意 | rad/callback | `0.05` | 1指令で許容する最大角度変化 |
| `effort_per_ampere` | 任意 | N·m/A相当 | `1.0` | 電流から`JointState.effort`への換算係数 |

関節角度変換は次の考え方です。

```text
motor_rad = (raw - zero_position_raw) × 2π / 4096
joint_rad = direction × motor_rad / gear_ratio
```

`lower_limit_deg`と`upper_limit_deg`は読み込み時にradへ変換されます。内部処理、ROSメッセージ、URDFの単位は従来どおりradです。従来の`lower_limit`と`upper_limit`も読み込めますが、1関節内でdeg形式とrad形式を混在させると設定エラーになります。

位置指令に適用される1周期の最大変化は、おおむね次の小さい方です。

```text
min(max_command_step, velocity_limit / update_rate_hz)
```

`effort_per_ampere`は正確な型式、電源電圧、外部減速比、伝達効率に依存します。初期値の`1.0`をトルク計測値として信用しないでください。

#### IDとモデル番号の確認

```bash
ros2 run dynamixel_arm_tools scan_bus \
  --port /dev/ttyUSB0 \
  --baudrate 3000000 \
  --min-id 1 \
  --max-id 7
```

最初は`expected_model_number: null`で通信を確認し、型式確定後に走査結果の番号を設定します。FakeTransport使用時は`null`のままにします。

#### ゼロ点と方向の決め方

1. モータTorqueをOFFにする。
2. アームを設計上の0 rad姿勢へ手で合わせる。
3. Dynamixel Wizard 2.0などでPresent Position生値を読む。
4. その値を`zero_position_raw`へ設定する。
5. 関節を設計上の正方向へ少し動かし、ROS角度が増えるか確認する。
6. 減る場合は`direction`を`1`から`-1`、またはその逆へ変更する。
7. 外部減速がある場合、モータ回転角／出力関節角を`gear_ratio`へ設定する。
8. 機械的ストッパより余裕を持たせ、0姿勢基準の関節角度をdegで`lower_limit_deg`と`upper_limit_deg`へ設定する。

設定を表示して構造を確認します。

```bash
ros2 run dynamixel_arm_tools inspect_config \
  ~/dynamixel_arm_ws/runtime_config/follower.yaml
```

### リーダー・フォロワー対応設定

`leader_to_follower.yaml`はフォロワー関節名をキーにします。

```yaml
joints:
  joint_1:
    leader: joint_1
    direction: 1
    scale: 1.0
    offset: 0.0
  joint_2:
    leader: joint_2
    direction: -1
    scale: 1.0
    offset: 0.0
  gripper_joint:
    leader: gripper_joint
    direction: 1
    scale: 0.8
    offset: 0.0
```

| キー | 既定値 | 単位 | 説明 |
|---|---|---|---|
| `leader` | フォロワーと同名 | string | 対応するリーダー関節名 |
| `direction` | `1.0` | 無次元 | リーダーとフォロワーの回転方向。通常`1`または`-1` |
| `scale` | `1.0` | 無次元 | リーダー角度に掛ける倍率 |
| `offset` | `0.0` | rad | 固定角度オフセット |

デッドマンを押した瞬間には、現在のリーダー・フォロワー姿勢差がクラッチオフセットとして追加されます。最終目標は次の形です。

```text
follower_target
  = direction × scale × leader_position
  + offset
  + clutch_offset
```

追従方向は、`require_deadman:=true`かつ低速設定で1軸ずつ確認します。

### `control_modes.yaml`

`dynamixel_arm_control/config/control_modes.yaml`は、人がモードと指令トピックの対応を確認するための文書です。**現在のプログラムはこのファイルを実行時に読み込みません。**

実際のモード追加・変更には、以下のコードも変更する必要があります。

- `mode_manager.py`の`MODES`
- `command_router.py`の`SOURCE_MODES`
- 必要な入力トピック、サービス、launch

### ROSノードパラメータの設定方法

現在のlaunchが公開していないノードパラメータを変更する場合は、次のいずれかを使います。

1. 対応するlaunchファイルの`parameters`へ追加する。
2. ノードを`ros2 run`で個別起動し、`-p`または`--params-file`を渡す。
3. 専用の運用launchを作成する。

ノード生成時にしか参照しないパラメータもあるため、原則として実行中の`ros2 param set`ではなく、起動時に指定して再起動します。

パラメータ確認コマンド:

```bash
ros2 param list /follower/motor_io
ros2 param get /follower/motor_io update_rate_hz
ros2 param describe /follower/motor_io command_timeout_sec
```

#### `motor_io_node`パラメータ

| パラメータ | 既定値 | 単位 | 説明 |
|---|---|---|---|
| `config_file` | 空 | path | 必須のアーム設定YAML |
| `update_rate_hz` | `50.0` | Hz | 状態読出しタイマー周期 |
| `command_topic` | `hardware/joint_commands` | topic | 位置指令入力 |
| `state_topic` | `hardware/joint_states` | topic | 実関節状態出力 |
| `applied_command_topic` | `applied_joint_command` | topic | 制限適用後の指令出力 |
| `command_timeout_sec` | `0.25` | s | 指令途絶と判定する時間 |
| `use_fake_transport` | `false` | bool | FakeTransportへ切替 |
| `torque_off_on_shutdown` | `true` | bool | 正常終了時にTorque OFFするか |

単独起動例:

```bash
ros2 run dynamixel_arm_driver motor_io_node --ros-args \
  -r __ns:=/follower \
  -p config_file:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  -p update_rate_hz:=50.0 \
  -p command_timeout_sec:=0.25
```

単独起動ではmode managerやcommand routerを経由しないため、通常運転では`follower.launch.py`を使用してください。

#### `mode_manager`パラメータ

| パラメータ | 既定値 | 説明 |
|---|---|---|
| `initial_mode` | `HOLD` | 起動時モード |
| `default_lease_timeout_sec` | `1.0` | 外部制御権の標準有効時間 |

`initial_mode`には`DISABLED`、`HOLD`、`LEADER_FOLLOWER`、`MOVEIT_SERVO`、`MOVEIT_PLAN`、`LEROBOT`、`REPLAY`、`CALIBRATION`、`FAULT`のいずれかを指定します。通常は`HOLD`から開始します。

#### `command_router`パラメータ

| パラメータ | 既定値 | 説明 |
|---|---|---|
| `output_topic` | `hardware/joint_commands` | 実機ドライバへ送る出力 |
| `state_topic` | `joint_states` | HOLD生成に使用する現在状態 |

`follower.launch.py`では`state_topic=hardware/joint_states`へ上書きしています。

#### `leader_follower_mapper`パラメータ

| パラメータ | 既定値 | 単位 | 説明 |
|---|---|---|---|
| `mapping_file` | 空 | path | 必須の対応設定YAML |
| `leader_state_topic` | `/leader/joint_states` | topic | リーダー状態 |
| `follower_state_topic` | `/follower/joint_states` | topic | フォロワー状態 |
| `output_topic` | `/follower/commands/leader` | topic | 追従指令出力 |
| `deadman_topic` | `/leader/deadman` | topic | デッドマン入力 |
| `require_deadman` | `true` | bool | デッドマンを必須にするか |
| `smoothing_alpha` | `0.35` | 0～1 | 1に近いほど応答が速く、0に近いほど平滑 |

#### `keyboard_servo`パラメータ

`dynamixel_arm_teleop/config/keyboard.yaml`を編集します。

| パラメータ | 既定値 | 単位 | 説明 |
|---|---|---|---|
| `planning_frame` | `base_link` | frame | Cartesian指令の基準フレーム |
| `linear_speed` | `0.04` | m/s | 並進速度 |
| `angular_speed` | `0.25` | rad/s | 回転速度 |
| `joint_speed` | `0.25` | rad/s | JointJog速度 |
| `command_timeout_sec` | `0.15` | s | キー入力停止後にゼロ指令を出すまでの時間 |
| `twist_topic` | `/servo_node/delta_twist_cmds` | topic | Cartesian指令先 |
| `joint_topic` | `/servo_node/delta_joint_cmds` | topic | JointJog指令先 |

最初は速度を小さくします。

```yaml
linear_speed: 0.01
angular_speed: 0.10
joint_speed: 0.10
```

独自ファイルで起動する例:

```bash
ros2 run dynamixel_arm_teleop keyboard_servo --ros-args \
  --params-file $HOME/dynamixel_arm_ws/runtime_config/keyboard.yaml
```

#### `gamepad_servo`パラメータ

`dynamixel_arm_teleop/config/dualshock4.yaml`を編集します。

| パラメータ | 既定値 | 説明 |
|---|---|---|
| `joy_topic` | `/joy` | `joy_node`の入力 |
| `twist_topic` | `/servo_node/delta_twist_cmds` | Cartesian指令先 |
| `joint_topic` | `/servo_node/delta_joint_cmds` | JointJog指令先 |
| `deadman_topic` | `/leader/deadman` | リーダー追従用デッドマン出力 |
| `planning_frame` | `base_link` | Cartesian指令基準フレーム |
| `deadman_button` | `4` | 押している間だけ指令を許可 |
| `mode_button` | `3` | Cartesian／Joint切替 |
| `next_joint_button` | `5` | 次の関節を選択 |
| `previous_joint_button` | `0` | 前の関節を選択 |
| `axis_x` | `1` | X移動／Jointモードの速度軸 |
| `axis_y` | `0` | Y移動軸 |
| `axis_z` | `4` | Z移動軸 |
| `axis_roll` | `3` | Roll軸 |
| `axis_pitch` | `2` | Pitch軸 |
| `axis_yaw` | `5` | Yaw軸 |
| `deadzone` | `0.12` | この絶対値未満の入力を0とする |
| `linear_speed` | `0.08` | 最大並進速度[m/s] |
| `angular_speed` | `0.35` | 最大回転速度[rad/s] |
| `joint_speed` | `0.40` | 最大関節速度[rad/s] |

OSや接続方式によってJoy番号は変わります。次を実行し、ボタンとスティックを1つずつ操作して`buttons`と`axes`の添字を確認します。

```bash
ros2 run joy joy_node
ros2 topic echo /joy
```

確認した添字を`dualshock4.yaml`へ設定します。軸方向が逆の場合は、現実装では軸ごとの符号パラメータがないため、コードへ符号設定を追加するか入力デバイス側で反転します。

### URDF／xacroで人が設定する項目

`dynamixel_arm_description/urdf/arm.urdf.xacro`の以下はすべて仮値です。

- `base_width` / `base_depth` / `base_height`
- `base_mass`
- `link_1_length`～`link_6_length`
- 各リンクの表示形状と衝突形状
- 各リンクの質量、重心、慣性テンソル
- 各関節の`origin xyz/rpy`
- 各関節の`axis`
- 各関節の`limit lower/upper/velocity/effort`
- `tool0`位置
- グリッパ形状と可動域

CADから得る値の単位は、長さm、角度rad、質量kg、慣性kg·m²です。表示用メッシュは軽量化し、衝突形状は単純形状または低ポリゴンメッシュにします。

#### 最初に決める座標系とゼロ姿勢

編集対象は[`arm.urdf.xacro`](src/dynamixel_arm_description/urdf/arm.urdf.xacro)です。まずCAD上で「全関節が0 radの姿勢」を決め、その姿勢で各関節の回転中心と回転軸を測ります。以下の数値例は書き方の説明用であり、このアームの実測値ではありません。

1. `base_link`の原点と向きを決めます。現在は台座底面中央を原点、上方向を+Z、正面を+X、左を+Yとする右手座標系です。
2. 各可動リンクの原点を、そのリンクを動かす関節の回転中心に置きます。例えば`link_2`の原点は`joint_2`の回転中心です。
3. 各リンク座標系の向きを決めます。ゼロ姿勢で親と同じ向きにそろえると`rpy="0 0 0"`にでき、軸の設定を理解しやすくなります。CADの座標系をそのまま使う場合は、その向きの差も設定します。
4. このゼロ姿勢で実機から読まれる関節角も0 radになるよう、実機YAMLの`zero_position_raw`を校正します。モータの生値2048が必ず設計上のゼロ姿勢とは限りません。

長さはm、角度はradです。CADの120 mmは`0.120`、90度は`1.570796`です。xacro内では`${pi / 2}`のような式も使えます。関節名`joint_1`～`joint_6`、`gripper_joint`は既存の設定とそろえたままにします。

#### 各関節の`origin xyz/rpy`に設定する値

`<joint>`内の`origin`は、**親リンク座標系から見た、関節角0のときの子リンク座標系の位置と向き**です。位置は回転中心に合わせます。ワールド座標で測った位置をそのまま全関節へ書くのではなく、各親リンクを基準に測ります。

| 属性 | 設定する内容 | 単位・例 |
|---|---|---|
| `xyz` | 親リンク原点から子の関節原点までの変位を、親リンクのX・Y・Z軸で表した値 | m。親から上に160 mmなら`0 0 0.160` |
| `rpy` | ゼロ姿勢における子座標系の、親座標系に対する向き | rad。向きが同じなら`0 0 0` |

`rpy`は固定軸Xまわりのroll、Yまわりのpitch、Zまわりのyawで、回転行列は`Rz(yaw) Ry(pitch) Rx(roll)`です。現在の関節角を入れる場所ではありません。関節の動きは別途、`axis`と`JointState.position`から計算されます。省略された`origin`は位置・姿勢とも0、`rpy`だけを省略した場合も`0 0 0`です。

例えばゼロ姿勢で、`link_1`原点から`joint_2`中心までがX方向30 mm、Z方向160 mm、座標系の向きが同じなら次のように書きます。

```xml
<joint name="joint_2" type="revolute">
  <parent link="$(arg prefix)link_1"/>
  <child link="$(arg prefix)link_2"/>
  <origin xyz="0.030 0 0.160" rpy="0 0 0"/>
  <axis xyz="0 1 0"/>
  <limit lower="-1.396263" upper="1.396263" velocity="0.30" effort="2.0"/>
</joint>
```

この例では回転中心をずらすのは`origin xyz`、回転方向を決めるのは`axis`です。リンクの見た目をずらす`visual/origin`とは役割が異なります。

現在のxacroは、リンクがゼロ姿勢で+Z方向に直列に並ぶ仮モデルです。

| 関節 | 現在の`origin xyz` | 実機に合わせて測る場所 |
|---|---|---|
| `joint_1` | `0 0 ${base_height}` | `base_link`原点から第1軸中心 |
| `joint_2` | `0 0 ${link_1_length}` | `link_1`原点から第2軸中心 |
| `joint_3` | `0 0 ${link_2_length}` | `link_2`原点から第3軸中心 |
| `joint_4` | `0 0 ${link_3_length}` | `link_3`原点から第4軸中心 |
| `joint_5` | `0 0 ${link_4_length}` | `link_4`原点から第5軸中心 |
| `joint_6` | `0 0 ${link_5_length}` | `link_5`原点から第6軸中心 |
| `tool0_fixed` | `0 0 ${link_6_length}` | `link_6`原点から選んだ手先基準点 |
| `gripper_joint` | 省略、つまり`0 0 0` | `tool0`原点からグリッパの回転中心 |

現在はすべての関節の`rpy`が省略されています。実機で軸間にX/Y方向のずれがあるなら、その成分も`xyz`へ入れます。`link_*_length`だけを変更しても、横方向のずれや座標系の傾きは表現できません。今の`base_link`は台座底面中央が原点です。台座の表示形状、衝突形状、重心を`base_height / 2`だけ+Zへ置き、第1軸中心を`base_height`だけ+Zへ置いています。

#### 各関節の`axis`に設定する値

`axis xyz`は**関節座標系で表した回転軸の単位ベクトル**です。回転中心の座標や回転角ではありません。`origin rpy`を設定した場合、その回転後の座標系で軸を指定します。

| 軸 | 記述 | 正の関節角の向き |
|---|---|---|
| 関節座標系のX軸まわり | `1 0 0` | +Xへ右手の親指を向け、指が曲がる向き |
| 関節座標系のY軸まわり | `0 1 0` | +Yへ右手の親指を向け、指が曲がる向き |
| 関節座標系のZ軸まわり | `0 0 1` | +Zへ右手の親指を向け、指が曲がる向き |

逆向きの軸は`0 -1 0`などと書けます。斜めの軸は長さ1のベクトルにします。ゼロベクトルは使いません。例えば`origin rpy="0 0 ${pi / 2}"`、`axis xyz="1 0 0"`なら、ゼロ姿勢でその軸は親座標系の+Yを向きます。

現在の仮設定は`joint_1: Z`、`joint_2: Y`、`joint_3: Y`、`joint_4: X`、`joint_5: Y`、`joint_6: Z`、`gripper_joint: Y`です。実機でもこの並びになると決めつけず、CADのモータ出力軸・軸受の中心線から判断してください。

実機YAMLの`direction`はエンコーダ値をURDFの正回転へ対応させる符号です。URDFで正方向を決めた後、手でその方向へ少し動かしたときにROSの関節角が増えるよう`direction`を決めます。表示が逆だからと両方の符号を同時に変更せず、まずモデルの軸、次に実機からの角度変換を確認します。

#### 各関節の`limit lower/upper/velocity/effort`に設定する値

本モデルの可動関節はすべて`revolute`なので、制限は以下の単位です。外部減速機がある場合も、**モータ軸ではなくロボットの出力関節側**の値を設定します。

| 属性 | 意味 | 値の決め方 |
|---|---|---|
| `lower` | 最小関節角、rad | ゼロ姿勢から負方向へ動かせる角度。機械ストッパ、配線、干渉の限界より内側に設定 |
| `upper` | 最大関節角、rad | ゼロ姿勢から正方向へ動かせる角度。同様に余裕を取り、`lower < upper`とする |
| `velocity` | 最大角速度、rad/s | モータ・減速機・負荷で許容できる出力軸速度以下にし、初回は低速に設定 |
| `effort` | 最大関節トルク、N·m | 正確なモータ型式、電流制限、外部減速機、構造強度、熱条件から決めた許容値 |

例えばゼロ姿勢を基準に機械的に±90度動く関節で、両端に10度の余裕を取るなら、ソフトウェア範囲は±80度です。`80 × pi / 180 = 1.396263`より、上のXML例の`lower/upper`になります。範囲は左右対称である必要はなく、例えば−20～100度なら`lower="-0.349066" upper="1.745329"`です。

速度の換算は`rad/s = deg/s × pi / 180`、または`rad/s = rpm × 2*pi / 60`です。仮にモータ軸の許容速度が30 rpm、外部減速比が5（モータ5回転で関節1回転）なら出力側は約0.628 rad/sです。実際の設定はさらに負荷や運転条件を考慮して下げます。Dynamixelの仕様が既に内蔵減速機後の出力軸速度なら、内蔵減速比を重ねて割らないでください。

`effort="2.0"`は2 Aではなく2 N·mです。前述のXML例の値も説明用で、実機に推奨するトルクではありません。カタログのストールトルクを連続使用可能な値として転記せず、許容電流と運転条件に対応するトルクを確認します。外部減速機がある場合は効率を含めた出力側トルクも検討します。

**この構成は位置指令であり、URDFの`effort`を書いてもDynamixelの電流制限やトルク制限レジスタは設定されません。** 実機内部の電流・PWM等の制限は別途設定してください。ドライバの`effort_per_ampere`も観測値の換算係数であり、トルク制限ではありません。位置・速度は次の「関節制限を同期する場所」に従って実機YAMLとMoveItへ反映します。MoveIt側を実機側より低速にすることもできます。

配線や機械ストッパがある関節は、モータ単体が回り続けられても安易に`continuous`へ変更しないでください。現ドライバの有限可動域設定とも整合させる必要があります。

#### リンク形状・質量・手先の設定

`<joint>`はリンク間の接続を表し、`<link>`内の各要素はそのリンク座標系を基準に設定します。

| 要素 | 設定する内容 |
|---|---|
| `visual/origin`と`geometry` | 表示形状の位置・姿勢・寸法。メッシュの場合はCAD出力時の原点と単位も確認 |
| `collision/origin`と`geometry` | 衝突判定に使う形状。可動部、モータ、ブラケット等を覆う単純形状や軽量メッシュ |
| `inertial/origin xyz` | そのリンクに固定された部品全体の重心位置、m |
| `inertial/origin rpy` | 慣性を表す座標系の向き。CADから出した慣性の基準軸に合わせる |
| `mass value` | リンクに固定された部品の合計質量、kg。隣の可動リンクの部品を二重計上しない |
| `inertia` | 重心を通る慣性座標系での慣性テンソル、kg·m²。CADの重心まわりの値と軸を確認 |

例えば原点から+Z方向へ伸びる長さ0.20 mの一様な円柱なら、円柱の中心を`visual`と`collision`の`origin xyz="0 0 0.10"`へ置き、重心も同じ位置になります。関節の`origin`を形状の中心へ移す必要はありません。現在の`simple_link`マクロはこの配置ですが、慣性値`0.01`は仮値です。実機のブラケット・モータ・配線等を含む質量特性へ置き換えてください。

CADの慣性がkg·mm²ならkg·m²へは`1e-6`倍、g·mm²なら`1e-9`倍です。CADが重心ではなく別の原点まわりの慣性を出している場合、その値をそのまま使わず、重心まわりへ変換してから記述します。

`tool0_fixed`には第6リンクから手先基準点までの位置・姿勢を設定します。例えばフランジ面中心と把持中心は異なる点なので、Servoで操作したい点を明確にします。`gripper_joint`も実際の回転中心と軸へ合わせます。現在は回転関節なので角度はradです。平行グリッパの開口幅をmで表したい場合は、関節型や機構モデルだけでなく、ドライバの角度変換・コントローラ・MoveIt設定も見直す必要があります。

#### 設定後の確認手順

1. 全関節0 radのCAD姿勢とURDF表示を比較し、各関節中心・手先位置が一致するか確認します。
2. 次のxacro展開と`check_urdf`で構文・リンク接続を確認します。これだけでは寸法や回転方向の正しさは保証されません。
3. RViz2でTF軸を表示し、各関節を1つずつ小さな正角へ動かして回転中心・方向を確認します。`display.launch.py`自体は関節状態を生成しないため、下記のように状態トピックを指定して読取専用実機の状態を使うか、別途模擬状態を配信します。
4. 実機YAMLの原点・方向・可動域、MoveItの制限、SRDFのホーム姿勢を更新し、形状変更後は自己衝突行列も再生成します。

18.1節の読取専用起動で姿勢を確認する場合は、重複するTF配信を避けるため`leader.launch.py`を`publish_tf:=false`で起動し、別ターミナルで次を実行します。

```bash
ros2 launch dynamixel_arm_description display.launch.py \
  joint_states_topic:=/leader/joint_states
```

編集したソースをlaunchへ反映するには、後述の再ビルド手順でdescriptionパッケージを更新してから`install/setup.bash`を読み込み、表示ノードを再起動してください。

URDF記法の参考: [ROS 2公式の可動ロボットモデル作成チュートリアル](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/Building-a-Movable-Robot-Model-with-URDF.html)、[URDFパーサの公式リポジトリ](https://github.com/ros/urdfdom)。

#### xacro引数と展開コマンド

| 引数 | 既定値 | 説明 |
|---|---|---|
| `prefix` | 空 | リンク名へ付ける接頭辞。リーダーTFでは`leader_`を使用 |
| `use_ros2_control` | `true` | ros2_control要素を含めるか |
| `command_topic` | `/follower/commands/ros2_control` | TopicBasedSystemの指令出力 |
| `state_topic` | `/follower/hardware/joint_states` | TopicBasedSystemの状態入力 |

xacro展開確認:

```bash
xacro \
  $(ros2 pkg prefix --share dynamixel_arm_description)/urdf/arm.urdf.xacro \
  use_ros2_control:=false \
  > /tmp/dynamixel_arm.urdf

check_urdf /tmp/dynamixel_arm.urdf
```

表示確認:

```bash
ros2 launch dynamixel_arm_description display.launch.py
```

### 関節制限を同期する場所

関節制限は目的別に複数箇所へ存在します。値が食い違うと、表示、計画、実機制限が一致しません。

| 場所 | 用途 | 現在の読込み状況 |
|---|---|---|
| `runtime_config/follower.yaml` | 実機ドライバの最終位置・速度・step制限 | 読込みあり。実機保護上の基準 |
| `arm.urdf.xacro`の`<limit>` | ロボットモデル、MoveItの基本制限 | 読込みあり |
| `dynamixel_arm_moveit_config/config/joint_limits.yaml` | MoveItの速度・加速度制限 | MoveItConfigsBuilderから読込み |
| `dynamixel_arm_description/config/joint_limits.yaml` | 参照用の制限一覧 | 現在のlaunchからは未読込み |

実機値を確定したら、少なくとも最初の3箇所を同じ安全側の値へ更新します。グリッパも忘れず同期してください。

### ros2_controlコントローラ設定

`dynamixel_arm_description/config/controllers.yaml`を設定します。

| 項目 | 既定値 | 説明 |
|---|---|---|
| `controller_manager.update_rate` | `50` Hz | ros2_control更新周期。通常はドライバの`update_rate_hz`と合わせる |
| `arm_controller.joints` | `joint_1`～`joint_6` | FollowJointTrajectory対象 |
| `command_interfaces` | `[position]` | 本構成は位置指令 |
| `state_interfaces` | `[position, velocity]` | 軌道制御で使用する状態 |
| `allow_partial_joints_goal` | `false` | 軌道目標で6軸すべてを要求 |
| `gripper_controller.joint` | `gripper_joint` | グリッパ関節名 |
| `action_monitor_rate` | `20.0` Hz | グリッパaction監視周期 |
| `goal_tolerance` | `0.02` rad | グリッパ到達許容差 |
| `max_effort` | `3.0` | グリッパactionの最大努力値 |

`arm_forward_position_controller`も定義されていますが、標準launchではspawnしません。同じposition command interfaceを使用する`arm_controller`と同時にactiveにはできません。

設定確認:

```bash
ros2 control list_controllers \
  --controller-manager /follower/controller_manager

ros2 control list_hardware_interfaces \
  --controller-manager /follower/controller_manager
```

### SRDF設定

`dynamixel_arm_moveit_config/config/arm.srdf`で以下を設定します。

- `arm`グループのbase=`base_link`、tip=`tool0`
- `gripper`グループ
- `home`姿勢
- end effector定義
- 自己衝突を除外する`disable_collisions`

URDFの形状を確定した後、MoveIt Setup Assistantで自己衝突行列を再生成します。

```bash
ros2 launch moveit_setup_assistant setup_assistant.launch.py
```

関節名、リンク名、group名`arm`を変更した場合は、kinematics、Servo、controller設定、テレオペ、LeRobot側も同時に変更する必要があります。

### MoveIt逆運動学設定

`dynamixel_arm_moveit_config/config/kinematics.yaml`:

| 項目 | 既定値 | 説明 |
|---|---|---|
| `kinematics_solver` | `kdl_kinematics_plugin/KDLKinematicsPlugin` | 逆運動学プラグイン |
| `kinematics_solver_search_resolution` | `0.005` | 探索分解能 |
| `kinematics_solver_timeout` | `0.05` s | 1回のIK上限時間 |
| `kinematics_solver_attempts` | `3` | 試行回数 |

IKが不安定な場合でも、先にURDFの軸、寸法、可動域を確認してからtimeoutやsolverを変更します。

### MoveIt関節制限

`dynamixel_arm_moveit_config/config/joint_limits.yaml`で各関節の以下を設定します。

```yaml
joint_limits:
  joint_1:
    has_velocity_limits: true
    max_velocity: 0.7
    has_acceleration_limits: true
    max_acceleration: 1.0
```

単位は速度rad/s、加速度rad/s²です。実機限界値そのものではなく、余裕を持たせた運用値にします。

### OMPL経路計画設定

`dynamixel_arm_moveit_config/config/ompl_planning.yaml`は通常そのまま開始できます。人が主に変更する項目は以下です。

| 項目 | 既定値 | 説明 |
|---|---|---|
| `planning_plugin` | `ompl_interface/OMPLPlanner` | 計画プラグイン |
| `start_state_max_bounds_error` | `0.1` | 開始状態の許容境界誤差 |
| `arm.planner_configs` | `RRTConnectkConfigDefault` | armグループで使うプランナー |
| `range` | `0.0` | RRTConnectの最大伸長。0は自動設定 |

request/response adaptersはMoveItバージョン依存性があるため、変更時は使用中のROS 2ディストリビューションのMoveIt資料を確認します。

### MoveItとcontroller actionの対応

`dynamixel_arm_moveit_config/config/moveit_controllers.yaml`:

| 項目 | 現在値 | 変更が必要な場合 |
|---|---|---|
| arm action | `/follower/arm_controller/follow_joint_trajectory` | 名前空間またはcontroller名を変更したとき |
| gripper action | `/follower/gripper_controller/gripper_cmd` | 名前空間またはcontroller名を変更したとき |
| arm joints | `joint_1`～`joint_6` | 関節構成を変更したとき |
| gripper joint | `gripper_joint` | グリッパ構成を変更したとき |

確認コマンド:

```bash
ros2 action list
ros2 action info /follower/arm_controller/follow_joint_trajectory
ros2 action info /follower/gripper_controller/gripper_cmd
```

### MoveIt Servo設定

`dynamixel_arm_moveit_config/config/servo.yaml`の全調整項目です。

| 項目 | 現在値 | 説明 |
|---|---|---|
| `command_in_type` | `speed_units` | 入力をm/s、rad/sとして扱う |
| `scale.linear` | `0.15` | 並進入力スケール |
| `scale.rotational` | `0.4` | 回転入力スケール |
| `scale.joint` | `0.5` | 関節入力スケール |
| `planning_frame` | `base_link` | 計画基準フレーム |
| `move_group_name` | `arm` | SRDFのMoveItグループ名 |
| `ee_frame_name` | `tool0` | エンドエフェクタ基準フレーム |
| `robot_link_command_frame` | `tool0` | ロボット相対指令フレーム |
| `publish_period` | `0.02` s | 出力周期。50 Hz相当 |
| `low_latency_mode` | `false` | 低遅延動作を使用するか |
| `incoming_command_timeout` | `0.15` s | 入力途絶判定 |
| `num_outgoing_halt_msgs_to_publish` | `4` | 停止時に送るhalt指令数 |
| `command_out_type` | `trajectory_msgs/JointTrajectory` | controllerへ送る型 |
| `command_out_topic` | `/follower/arm_controller/joint_trajectory` | 軌道controller入力 |
| `joint_topic` | `/follower/joint_states` | 関節状態入力 |
| `status_topic` | `~/status` | Servo状態。現在は`/servo_node/status` |
| `cartesian_command_in_topic` | `~/delta_twist_cmds` | Cartesian入力 |
| `joint_command_in_topic` | `~/delta_joint_cmds` | JointJog入力 |
| `publish_joint_positions` | `true` | 位置を出力へ含める |
| `publish_joint_velocities` | `true` | 速度を出力へ含める |
| `publish_joint_accelerations` | `false` | 加速度を出力へ含める |
| `check_collisions` | `true` | 衝突監視を有効化 |
| `collision_check_rate` | `10.0` Hz | 衝突確認周期 |
| `self_collision_proximity_threshold` | `0.01` m | 自己衝突接近しきい値 |
| `scene_collision_proximity_threshold` | `0.02` m | 環境衝突接近しきい値 |
| `lower_singularity_threshold` | `15.0` | 特異点減速開始しきい値 |
| `hard_stop_singularity_threshold` | `30.0` | 特異点停止しきい値 |
| `joint_limit_margin` | `0.1` rad | 関節限界手前の余裕 |
| `halt_all_joints_in_joint_mode` | `true` | 停止時に全関節をhalt |
| `smoothing_filter_plugin_name` | Butterworth | 出力平滑化プラグイン |

初回はテレオペ側の速度とServo側のスケールの両方を小さくし、衝突監視を無効化せずに確認します。Servo設定名や意味はMoveItのバージョンで変わる可能性があるため、Jazzy以外へ移行するときは公式サンプルと比較してください。

### RViz2設定

`dynamixel_arm_description/rviz/follower.rviz`では主に以下を人が変更できます。

- `Fixed Frame`: 通常`base_link`
- RobotModelのDescription Topic
- Grid、TF、Planning SceneなどのDisplay
- カメラ視点、背景色

MoveIt MotionPlanningパネルを恒久的に使う場合は、RViz2上で追加・配置して設定ファイルを保存します。

### `ArmClient`で人が指定する項目

```python
ArmClient(
    namespace="/follower",
    owner="lerobot_policy",
    joint_names=[
        "joint_1", "joint_2", "joint_3",
        "joint_4", "joint_5", "joint_6",
        "gripper_joint",
    ],
)
```

| 引数 | 既定値 | 説明 |
|---|---|---|
| `namespace` | `/follower` | APIが接続するアーム名前空間 |
| `owner` | `lerobot` | 制御所有者としてログ・状態へ表示する一意名 |
| `joint_names` | 標準7関節 | 外部actionで許可する関節名 |

制御権取得時の`timeout_sec`は、ネットワーク遅延より十分長く、プロセス停止を速やかに検出できる値にします。

```python
arm.acquire_control(timeout_sec=1.0)
```

### ROSネットワークとDDSの任意設定

複数台PCを同じネットワークで使用する場合、全端末で同じ`ROS_DOMAIN_ID`を設定します。

```bash
export ROS_DOMAIN_ID=42
```

恒久設定する場合:

```bash
echo 'export ROS_DOMAIN_ID=42' >> ~/.bashrc
```

異なるDDS実装を使う場合も全ノードで統一します。MoveIt公式が案内するCycloneDDSを使う例:

```bash
sudo apt install ros-jazzy-rmw-cyclonedds-cpp
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
```

単一PCで始める場合は、既定DDSのままで構いません。

### 設定変更後に再ビルドが必要か

| 変更対象 | 再ビルド | 必要な操作 |
|---|---:|---|
| `runtime_config/*.yaml` | 不要 | 対象ノードを再起動 |
| `src/*/config/*.yaml` | 推奨 | 対象パッケージを再ビルドし再source |
| URDF/xacro/SRDF/RViz設定 | 推奨 | description／MoveItパッケージを再ビルド |
| Pythonコード | `--symlink-install`なら通常不要 | ノードを再起動。確実にするなら再ビルド |
| `msg` / `srv` | 必須 | interfacesと依存パッケージを再ビルド |
| `package.xml` / `setup.py` / `CMakeLists.txt` | 必須 | 対象パッケージを再ビルド |

パッケージを限定して再ビルドする例:

```bash
cd ~/dynamixel_arm_ws
source /opt/ros/jazzy/setup.bash

colcon build --symlink-install --packages-select \
  dynamixel_arm_description \
  dynamixel_arm_moveit_config \
  dynamixel_arm_teleop

source install/setup.bash
```

### 設定整合性チェックリスト

実機起動前に以下が一致していることを確認します。

- Dynamixel本体とYAMLのID、baudrate、Protocol
- follower/leaderの`zero_position_raw`、`direction`、`gear_ratio`
- follower YAML、URDF、MoveIt joint limitsの可動域と速度
- URDFと実機の関節軸、リンク長、原点
- SRDFのgroup名とServoの`move_group_name`
- URDFの`tool0`とServoの`ee_frame_name`
- ros2_control controller名とMoveIt action名
- Servo入出力トピックとteleopトピック
- leader mappingの関節名と両アームの関節名
- Joyのボタン・軸番号と実デバイス出力
- LeRobot側の関節順序、単位、名前空間
- すべてのPCの`ROS_DOMAIN_ID`とDDS実装

## 3. ソースコードを読む順番

低レイヤから読む場合は、次の順番がおすすめです。

1. `dynamixel_arm_core/exceptions.py`
2. `dynamixel_arm_core/types.py`
3. `dynamixel_arm_core/control_table.py`
4. `dynamixel_arm_core/configuration.py`
5. `dynamixel_arm_core/joint_converter.py`
6. `dynamixel_arm_core/transport/base.py`
7. `dynamixel_arm_core/transport/fake.py`
8. `dynamixel_arm_core/transport/dynamixel_sdk.py`
9. `dynamixel_arm_core/bus.py`
10. `dynamixel_arm_driver/motor_io_node.py`
11. `dynamixel_arm_interfaces/msg`と`srv`
12. `dynamixel_arm_control/mode_manager.py`
13. `dynamixel_arm_control/command_router.py`
14. `dynamixel_arm_control/leader_follower_mapper.py`
15. `dynamixel_arm_description/urdf`
16. `dynamixel_arm_moveit_config/config`
17. `dynamixel_arm_teleop`
18. `dynamixel_arm_api`
19. `dynamixel_arm_bringup/launch`

## 4. 推奨動作環境

基準環境は以下です。

- Ubuntu Desktop 24.04
- ROS 2 Jazzy
- Python 3.12（Ubuntu 24.04標準）
- MoveIt 2
- ros2_control / ros2_controllers
- Dynamixel SDK
- `topic_based_ros2_control`
- U2D2などXM430/XM540に対応したUSBインターフェース

WindowsやWSL2でも一部は動かせますが、USBシリアル、RViz2、ゲームパッドの設定が増えるため、初回の実機立ち上げにはネイティブUbuntuを推奨します。

公式資料:

- [ROS 2 Ubuntuインストール](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)
- [MoveIt 2 Binary Install](https://moveit.ai/install-moveit2/binary/)
- [ros2_control Getting Started](https://control.ros.org/jazzy/doc/getting_started/getting_started.html)
- [Dynamixel SDK](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/download/)
- [topic_based_ros2_control](https://github.com/PickNikRobotics/topic_based_ros2_control)

## 5. ROS 2 Jazzyのインストール

UTF-8 localeと必要ツールを設定します。

```bash
sudo apt update
sudo apt install -y locales software-properties-common curl

sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo add-apt-repository universe
```

ROS aptリポジトリを登録します。

```bash
export ROS_APT_SOURCE_VERSION=$(curl -s \
  https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest \
  | grep -F "tag_name" | awk -F'"' '{print $4}')

curl -L -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"

sudo dpkg -i /tmp/ros2-apt-source.deb
```

ROS 2 Desktopと開発ツールをインストールします。

```bash
sudo apt update
sudo apt upgrade
sudo apt install -y ros-jazzy-desktop ros-dev-tools
```

ROS環境を読み込みます。

```bash
source /opt/ros/jazzy/setup.bash
```

毎回自動で読み込む場合は、次を追加します。

```bash
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc
```

## 6. 追加依存関係のインストール

```bash
sudo apt install -y \
  ros-jazzy-moveit \
  ros-jazzy-moveit-servo \
  ros-jazzy-ros2-control \
  ros-jazzy-ros2-controllers \
  ros-jazzy-topic-based-ros2-control \
  ros-jazzy-dynamixel-sdk \
  ros-jazzy-joy \
  python3-colcon-common-extensions \
  python3-rosdep
```

`ros-jazzy-topic-based-ros2-control`がaptで見つからない場合だけ、ソースをワークスペースへ追加します。

```bash
cd ~/dynamixel_arm_ws/src
git clone https://github.com/PickNikRobotics/topic_based_ros2_control.git
```

## 7. ワークスペース配置

Ubuntu側でプロジェクトルートを次の場所へ置く例です。

```text
~/dynamixel_arm_ws/
├── src/
├── docs/
├── README.md
└── arm_CAD/
```

`src/dynamixel_arm_core`などが存在することを確認します。

```bash
cd ~/dynamixel_arm_ws
ls src
```

## 8. rosdepとビルド

初めてrosdepを使用する環境だけ初期化します。

```bash
sudo rosdep init
```

すでに初期化済みというメッセージが出た場合は、そのまま続けます。

```bash
rosdep update

cd ~/dynamixel_arm_ws
rosdep install \
  --from-paths src \
  --ignore-src \
  --rosdistro jazzy \
  -r -y
```

ビルドします。

```bash
cd ~/dynamixel_arm_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

メモリ不足などで並列ビルドが失敗する場合は、逐次ビルドします。

```bash
colcon build --symlink-install --executor sequential
```

ビルド結果を読み込みます。

```bash
source ~/dynamixel_arm_ws/install/setup.bash
```

新しいターミナルごとに、次の2行が必要です。

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamixel_arm_ws/install/setup.bash
```

必要なら自動読込みを設定します。

```bash
echo 'source ~/dynamixel_arm_ws/install/setup.bash' >> ~/.bashrc
```

パッケージを確認します。

```bash
ros2 pkg list | grep dynamixel_arm
```

## 9. 実機設定ファイルの作成

サンプルを直接変更せず、運転用設定をコピーします。

```bash
mkdir -p ~/dynamixel_arm_ws/runtime_config

cp \
  ~/dynamixel_arm_ws/src/dynamixel_arm_bringup/config/follower.example.yaml \
  ~/dynamixel_arm_ws/runtime_config/follower.yaml

cp \
  ~/dynamixel_arm_ws/src/dynamixel_arm_bringup/config/leader.example.yaml \
  ~/dynamixel_arm_ws/runtime_config/leader.yaml

cp \
  ~/dynamixel_arm_ws/src/dynamixel_arm_control/config/leader_to_follower.example.yaml \
  ~/dynamixel_arm_ws/runtime_config/leader_to_follower.yaml
```

以下を実機に合わせて編集します。

- `bus.port`
- `bus.baudrate`
- `id`
- `model`
- `expected_model_number`
- `zero_position_raw`
- `direction`
- `gear_ratio`
- `lower_limit_deg` / `upper_limit_deg`
- `velocity_limit`
- `max_command_step`
- `effort_per_ampere`

初回確認ではフォロワーもTorque OFFにします。

```yaml
arm:
  torque_on_activate: false
```

リーダーは必ず以下を維持します。

```yaml
arm:
  read_only: true
  torque_on_activate: false
```

設定ファイルを実機へ接続せず検査できます。

```bash
ros2 run dynamixel_arm_tools inspect_config \
  ~/dynamixel_arm_ws/runtime_config/follower.yaml

ros2 run dynamixel_arm_tools inspect_config \
  ~/dynamixel_arm_ws/runtime_config/leader.yaml
```

## 10. Dynamixel本体の事前設定

Dynamixel Wizard 2.0などで、各モータについて次を確認します。

- Protocol 2.0
- 7台すべてで同じbaudrate
- 同一バス内でIDが重複していない
- Position Control Mode
- 起動時Torque OFF
- モータ、電源、USB変換器のTTL／RS-485種別が一致している
- 電源電圧と電源容量が適切である

設定例では以下を想定しています。

```yaml
# follower.yaml
bus:
  port: /dev/ttyUSB0
  baudrate: 3000000
```

```yaml
# leader.yaml
bus:
  port: /dev/ttyUSB1
  baudrate: 3000000
```

## 11. USBシリアル権限

ポートを確認します。

```bash
ls -l /dev/ttyUSB*
ls -l /dev/ttyACM*
```

ユーザーをシリアルポート利用グループへ追加します。

```bash
sudo usermod -aG dialout "$USER"
```

設定反映のため、一度ログアウトして再ログインします。

## 12. 安全な初回起動順序

次の順番で確認してください。

1. 設定ファイル検査
2. FakeTransportでROS構成確認
3. バス走査
4. Torque OFFで状態取得
5. RViz2と実機姿勢の一致確認
6. 1軸ずつ原点、方向、可動域確認
7. フォロワーTorque ONとHOLD
8. リーダー・フォロワー
9. MoveIt Servo
10. LeRobot

## 13. バス走査

バス走査はTorqueレジスタへ触れません。アームを支持し、非常停止を準備した状態で実行します。

```bash
ros2 run dynamixel_arm_tools scan_bus \
  --port /dev/ttyUSB0 \
  --baudrate 3000000 \
  --min-id 1 \
  --max-id 7
```

リーダー側も確認します。

```bash
ros2 run dynamixel_arm_tools scan_bus \
  --port /dev/ttyUSB1 \
  --baudrate 3000000 \
  --min-id 1 \
  --max-id 7
```

表示されたモデル番号は、型式確認後に`expected_model_number`へ設定できます。

## 14. 実機なしのFake起動

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  use_fake_transport:=true \
  initial_mode:=HOLD
```

別ターミナルで状態を確認します。

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamixel_arm_ws/install/setup.bash

ros2 topic echo /follower/joint_states --once
ros2 topic echo /follower/arm_status --once
ros2 control list_controllers \
  --controller-manager /follower/controller_manager
```

Fake使用時は`expected_model_number: null`の設定を使用してください。Fakeの角度値は実機校正値ではなく、ROSノード接続確認用です。

## 15. RViz2表示

フォロワーが起動している状態で、別ターミナルから起動します。

```bash
ros2 launch dynamixel_arm_description display.launch.py \
  joint_states_topic:=/follower/joint_states
```

MoveItを起動しなくても、関節状態とTFを可視化できます。

## 16. フォロワーをTorque OFFで起動

`follower.yaml`が次の設定であることを確認します。

```yaml
torque_on_activate: false
```

起動します。

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  config_file:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  initial_mode:=HOLD
```

別ターミナルで確認します。

```bash
ros2 topic hz /follower/hardware/joint_states
ros2 topic echo /follower/hardware/joint_states --once
ros2 topic echo /follower/diagnostics --once
```

以下を確認します。

- 7関節すべてが表示される
- 手で動かした方向と関節角度の符号が一致する
- RViz2と実機姿勢が一致する
- 温度、電圧、ハードウェアエラーに異常がない
- 原点付近で表示角度が期待値になる

## 17. フォロワーのTorque ON

原点、方向、可動域を確認した後にだけ変更します。

```yaml
torque_on_activate: true
```

非常停止を準備し、アームを支持して再起動します。

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  config_file:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  initial_mode:=HOLD
```

ドライバは現在角を目標角へコピーしてからTorque ONしますが、ゼロ点、方向、減速比、可動域が間違っている場合の安全は保証できません。

正常終了時は`Ctrl+C`で停止します。ドライバは終了処理でTorque OFFを試みます。ただしプロセス強制終了、PC停止、USB切断に備え、物理非常停止を必ず用意してください。

## 18. リーダーアーム単独起動

```bash
ros2 launch dynamixel_arm_bringup leader.launch.py \
  config_file:=$HOME/dynamixel_arm_ws/runtime_config/leader.yaml \
  publish_tf:=true
```

関節状態を確認します。

```bash
ros2 topic echo /leader/joint_states
```

リーダーは`read_only: true`により位置指令を拒否し、Torque OFFで動作します。

### 18.1 アーム1台だけで直接教示する（手で動かして記録）

2台のアームを用意する必要はありません。1台を読取専用の「リーダー」として起動し、手で動かした関節角を記録します。ここでのリーダー／フォロワーは起動時の役割であり、同じ実機を用途に応じて使い分けられます。MoveItは不要です。

前節までのビルド・実機校正を済ませ、各ターミナルでROS 2とワークスペースの`setup.bash`を読み込んでください。

1. 使用する1台の校正済み設定をコピーします。

   ```bash
   cp ~/dynamixel_arm_ws/runtime_config/follower.yaml \
      ~/dynamixel_arm_ws/runtime_config/teaching.yaml
   ```

2. `teaching.yaml`の`arm`セクションを次のように変更します。`bus.port`はその1台の接続先を指定し、モータID・原点・回転方向などの`joints`設定は校正済みの値を使います。`leader.example.yaml`の別アーム用ポートや仮の校正値へ置き換えないでください。

   ```yaml
   arm:
     name: teaching
     role: leader
     read_only: true
     torque_on_activate: false
     bus_watchdog_ms: 0
   ```

3. アームを支持してから、読取専用で起動します。**起動時にTorque OFFになるため、自重で落下しないよう支持してください。** 重力補償や力制御による教示は実装されていません。状態読出しのため、モータ電源と通信接続は必要です。

   ```bash
   ros2 launch dynamixel_arm_bringup leader.launch.py \
     config_file:=$HOME/dynamixel_arm_ws/runtime_config/teaching.yaml \
     use_fake_transport:=false \
     publish_tf:=true
   ```

4. 別ターミナルで関節状態が届くことを確認します。

   ```bash
   ros2 topic echo /leader/joint_states --once
   ```

5. 記録用ターミナルで次を実行し、アームを手で動かします。終了時は記録側で`Ctrl+C`を押します。出力先には未作成のディレクトリ名を指定してください。

   ```bash
   ros2 bag record -o ~/single_arm_teaching_01 /leader/joint_states
   ```

この記録は時刻付きの関節状態です。実機への軌道再生やLeRobotデータセットへの変換は自動では行いません。`ros2 bag play`だけではモータへの動作指令になりません。

キーボード操作へ切り替える場合は、アームを支持したまま`leader.launch.py`を`Ctrl+C`で終了し、次の20節の手順で元の校正済み`follower.yaml`を使って起動します。同じ実機のシリアルポートをリーダーとフォロワーから同時に開かないでください。`HOLD`もTorque OFFではないため、手で動かす教示には上記の読取専用設定を使います。

## 19. リーダー・フォロワー直接教示

```bash
ros2 launch dynamixel_arm_bringup leader_follower.launch.py \
  follower_config:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  leader_config:=$HOME/dynamixel_arm_ws/runtime_config/leader.yaml \
  mapping_file:=$HOME/dynamixel_arm_ws/runtime_config/leader_to_follower.yaml
```

標準ではデッドマン入力が必要です。DualShock 4を使用する場合は、別ターミナルでJoyドライバを起動します。

```bash
ros2 run joy joy_node
```

さらに別ターミナルで変換ノードを起動します。

```bash
ros2 run dynamixel_arm_teleop gamepad_servo \
  --ros-args \
  --params-file "$(ros2 pkg prefix --share dynamixel_arm_teleop)/config/dualshock4.yaml"
```

標準設定ではL1を押している間だけ追従します。OSやゲームパッドドライバによってボタン番号が異なるため、`dualshock4.yaml`を調整してください。

デッドマンを無効化する起動方法もありますが、支持台上での低速確認以外では使用しないでください。

```bash
ros2 launch dynamixel_arm_bringup leader_follower.launch.py \
  follower_config:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  leader_config:=$HOME/dynamixel_arm_ws/runtime_config/leader.yaml \
  mapping_file:=$HOME/dynamixel_arm_ws/runtime_config/leader_to_follower.yaml \
  require_deadman:=false
```

## 20. MoveIt Servo＋キーボード

この操作も**アーム1台だけ**で利用できます。その1台をフォロワーとして起動し、キーボードから指令を送ります。リーダー実機、`leader.launch.py`、関節対応設定、リーダー用デッドマン入力は不要です。18.1節の手動教示から切り替える場合は、先に読取専用ノードを終了してください。

実機なしで先に経路を確認する場合は、[`keyboard_simulator.launch.py`](docs/simulation.md)を使用してください。以下は実機を動かす手順です。

実機では校正済み設定を明示するため、初回はまとめlaunchではなく分割起動します。

### ターミナル1: フォロワー

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  config_file:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  initial_mode:=MOVEIT_SERVO
```

### ターミナル2: move_group

```bash
ros2 launch dynamixel_arm_moveit_config move_group.launch.py
```

### ターミナル3: MoveIt Servo

```bash
ros2 launch dynamixel_arm_moveit_config servo.launch.py
```

### ターミナル4: Servo有効化

```bash
ros2 service call \
  /servo_node/switch_command_type \
  moveit_msgs/srv/ServoCommandType \
  "{command_type: 1}"
```

### ターミナル5: キーボード

```bash
ros2 run dynamixel_arm_teleop keyboard_servo \
  --ros-args \
  --params-file "$(ros2 pkg prefix --share dynamixel_arm_teleop)/config/keyboard.yaml"
```

キー割当は以下です。

| キー | 動作 |
|---|---|
| `W` / `S` | X正負方向 |
| `A` / `D` | Y正負方向 |
| `R` / `F` | Z正負方向 |
| `U` / `O` | Roll正負方向 |
| `I` / `K` | Pitch正負方向 |
| `J` / `L` | Yaw正負方向 |
| `M` | Cartesian／Jointモード切替 |
| `1`～`6` | 操作する関節を選択 |
| `+` / `-` | 選択関節を正逆方向へ移動 |
| Space | 停止指令 |
| `Q` | 終了 |

MoveIt Servoには衝突、特異点、関節制限の監視があります。ただしURDFの寸法と衝突形状が正しくなければ、正しい判定はできません。

キーボード操作中の関節状態を記録する場合は、別ターミナルで次を実行します。手動教示時とは状態トピックが異なります。

```bash
ros2 bag record -o ~/single_arm_keyboard_01 /follower/joint_states
```

終了時はSpaceで停止指令を送り、`Q`でキーボードを終了します。記録と各launchはそれぞれ`Ctrl+C`で終了してください。実機ドライバは正常終了時に既定でTorque OFFにするため、フォロワーを終了する前にアームを支持してください。

## 21. MoveIt Servo＋DualShock 4

フォロワー、move_group、Servo、Servo有効化までは前節と同じです。その後、次を起動します。

```bash
ros2 run joy joy_node
```

```bash
ros2 run dynamixel_arm_teleop gamepad_servo \
  --ros-args \
  --params-file "$(ros2 pkg prefix --share dynamixel_arm_teleop)/config/dualshock4.yaml"
```

標準ではL1がデッドマン、TriangleがCartesian／Joint切替、R1とSquareが操作関節切替です。

## 22. LeRobot接続

LeRobotのデータセット、カメラ、VLAモデル、学習コードは別ワークスペースで管理します。このワークスペース側ではリーダーとフォロワーの状態・指令APIを提供します。

まずフォロワーをHOLDで起動します。

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  config_file:=$HOME/dynamixel_arm_ws/runtime_config/follower.yaml \
  initial_mode:=HOLD
```

データ収集でリーダーを使う場合は、別ターミナルで起動します。

```bash
ros2 launch dynamixel_arm_bringup leader.launch.py \
  config_file:=$HOME/dynamixel_arm_ws/runtime_config/leader.yaml
```

Pythonから観測を読む最小例です。

```python
from dynamixel_arm_api import ArmClient

with ArmClient(namespace="/follower", owner="lerobot_record") as arm:
    arm.wait_until_ready()
    print(arm.status())
    print(arm.observation())
```

動作指令を送る場合は、最初に`LEROBOT`モードの制御権を取得します。

```python
from dynamixel_arm_api import ArmClient

with ArmClient(namespace="/follower", owner="lerobot_policy") as arm:
    arm.wait_until_ready()
    arm.acquire_control()

    observation = arm.observation()
    arm.send_joint_positions(observation.position)
```

`ArmClient`は制御権トークンの生存通知を自動送信します。クライアント停止などで通知が途絶えると、モード管理ノードはHOLDへ戻ります。

LeRobot側でPython仮想環境を使用する場合、ROSの`rclpy`を参照できるよう、同じPythonバージョンで`--system-site-packages`を使う方法があります。

```bash
python3 -m venv --system-site-packages ~/venvs/lerobot
source ~/venvs/lerobot/bin/activate
source /opt/ros/jazzy/setup.bash
source ~/dynamixel_arm_ws/install/setup.bash
```

## 23. 主なROSインターフェース

### 状態

| 名前 | 型 | 内容 |
|---|---|---|
| `/follower/hardware/joint_states` | `sensor_msgs/JointState` | ドライバが取得した実機状態 |
| `/follower/joint_states` | `sensor_msgs/JointState` | ros2_control標準状態 |
| `/follower/applied_joint_command` | `sensor_msgs/JointState` | 制限適用後に実機へ書いた目標 |
| `/follower/arm_status` | `dynamixel_arm_interfaces/ArmStatus` | モード、所有者、故障状態 |
| `/follower/diagnostics` | `diagnostic_msgs/DiagnosticArray` | 通信、温度、電圧、エラー |
| `/leader/joint_states` | `sensor_msgs/JointState` | Torque OFFリーダーの状態 |

### 指令

| トピック | 許可モード |
|---|---|
| `/follower/commands/leader` | `LEADER_FOLLOWER` |
| `/follower/commands/lerobot` | `LEROBOT` |
| `/follower/commands/replay` | `REPLAY` |
| `/follower/commands/ros2_control` | `MOVEIT_SERVO`, `MOVEIT_PLAN` |
| `/follower/commands/calibration` | `CALIBRATION` |

## 24. 状態確認コマンド

```bash
ros2 node list
ros2 topic list
ros2 service list
```

```bash
ros2 topic echo /follower/arm_status --once
ros2 topic echo /follower/diagnostics --once
ros2 topic hz /follower/hardware/joint_states
```

```bash
ros2 control list_controllers \
  --controller-manager /follower/controller_manager
```

## 25. よくある問題

### パッケージが見つからない

```text
Package 'dynamixel_arm_...' not found
```

ROS本体とワークスペースを読み込みます。

```bash
source /opt/ros/jazzy/setup.bash
source ~/dynamixel_arm_ws/install/setup.bash
```

### シリアルポートを開けない

```text
Permission denied: /dev/ttyUSB0
```

`dialout`グループへの追加と、ログアウト・ログインを確認します。

### Dynamixelを検出できない

以下を確認します。

- USBポート名
- baudrate
- Protocol 2.0
- モータID
- TTL／RS-485種別
- 電源電圧
- U2D2側の配線

### `topic_based_ros2_control`が見つからない

```bash
ros2 pkg prefix topic_based_ros2_control
```

見つからなければaptパッケージまたはソース版を導入し、再ビルドします。

### コントローラがactiveにならない

```bash
ros2 control list_controllers \
  --controller-manager /follower/controller_manager
```

`joint_state_broadcaster`、`arm_controller`、`gripper_controller`の状態と、controller managerのログを確認します。

### MoveIt Servoが指令を受け付けない

以下を確認します。

- フォロワーが`MOVEIT_SERVO`モードである
- `/servo_node/switch_command_type`を呼んだ
- `/follower/joint_states`が継続配信されている
- Servo入力トピックへ指令が届いている
- `arm_controller`がactiveである

### RViz2と実機姿勢が一致しない

以下を確認します。

- `zero_position_raw`
- `direction`
- `gear_ratio`
- URDFのjoint axis
- URDFのjoint origin
- リンク寸法

### 簡易シミュレータで指令値は変わるがアームが動かない

次の順にtopicを確認します。

```bash
ros2 topic echo /follower/hardware/joint_commands
ros2 topic echo /follower/applied_joint_command
ros2 topic echo /follower/hardware/joint_states
ros2 topic echo /follower/joint_states
```

詳しい切り分けは[`docs/simulation.md`](docs/simulation.md)を参照してください。

## 26. 実機投入前に確定する項目

1. URDFのリンク寸法、関節軸、原点、質量、慣性、衝突形状
2. 各DynamixelのID、正確な型式番号、ゼロ点、回転方向、減速比
3. 機械的可動域、最大速度、1周期の最大指令変化量
4. XM430/XM540各型式に対応する電流―トルク換算値
5. Dynamixel内部の電流、PWM、速度、位置制限
6. MoveItの自己衝突行列と環境衝突形状
7. 通信断、USB抜去、過熱、過負荷時の停止動作
8. 学習ポリシー出力に対する速度・加速度・作業領域監視

このコードは研究開発用の基礎実装です。ソフトウェアの`Stop`や`FAULT`は、物理非常停止やモータ電源遮断の代替ではありません。

## 27. 関連資料

- [設計](docs/architecture.md)
- [ROSインターフェース](docs/interfaces.md)
- [安全と実機設定](docs/safety.md)
