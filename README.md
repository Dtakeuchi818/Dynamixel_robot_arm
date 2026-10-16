# Dynamixel 6軸ロボットアーム 基礎制御

XM430/XM540を用いた6軸アーム＋1軸グリッパの基礎制御を、LeRobot/VLAプロジェクトから分離して再利用するためのROS 2ワークスペースです。

Dynamixel通信、リーダー・フォロワー、状態取得、外部APIはMoveItに依存しません。経路計画やキーボード／ゲームパッド操作が必要な運転時だけMoveIt 2を追加します。

> **重要:** 現在のモータID、原点、回転方向、可動域、リンク寸法、質量、慣性は例または仮値です。実機接続前に必ず校正してください。このソースはまだ実機でのビルド・動作検証を行っていません。物理非常停止とモータ電源遮断手段を別途用意してください。

## 1. 全体構成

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
  motor_io_node ──── ROS 2とDynamixelBusの橋渡し
        │
        ▼
  DynamixelBus ───── 制限、単位変換、同期読書き
        │
        ▼
  Transport ──────── Dynamixel SDKまたはFakeTransport
        │
        ▼
  XM430 / XM540 × 7
```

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

`motor_io_node.py`がシリアルポートを排他的に所有し、`DynamixelBus`とROS 2を接続します。

主な処理は以下です。

- 実関節状態を`JointState`として配信
- 指令値の有限値・関節名・変化量を検査
- 指令途絶時に現在位置保持へ移行
- 接続時に現在角を目標値へ設定してからTorque ON
- リーダー設定ではTorque OFFを強制
- 電流、温度、電圧、ハードウェアエラーをdiagnosticsへ配信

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
| `config/control_modes.yaml` | 制御モード設定 |

利用可能なモードは`HOLD`、`LEADER_FOLLOWER`、`MOVEIT_SERVO`、`MOVEIT_PLAN`、`LEROBOT`、`REPLAY`、`CALIBRATION`、`FAULT`です。

### 2.5 `dynamixel_arm_description`

ロボットの形状とros2_control接続を定義します。

| ファイル | 役割 |
|---|---|
| `urdf/arm.urdf.xacro` | 6軸＋グリッパのリンク、関節、衝突形状、慣性 |
| `urdf/arm_ros2_control.xacro` | topic-based ros2_control hardware定義 |
| `config/controllers.yaml` | JointState、軌道、グリッパコントローラ |
| `config/joint_limits.yaml` | ros2_control側の関節制限 |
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
| `launch/follower.launch.py` | フォロワー、制御管理、ros2_control、TF |
| `launch/leader.launch.py` | リーダーをTorque OFFで起動 |
| `launch/leader_follower.launch.py` | リーダー追従による直接教示 |
| `launch/keyboard_servo.launch.py` | フォロワー＋MoveIt Servo＋キーボード |
| `launch/gamepad_servo.launch.py` | フォロワー＋MoveIt Servo＋ゲームパッド |
| `launch/lerobot_ready.launch.py` | LeRobot収録用にリーダーとフォロワーを起動 |

まとめlaunchの一部は標準の`*.example.yaml`を使います。実機の初回起動では、後述のように校正済み設定を指定して個別に起動してください。

### 2.10 `dynamixel_arm_tools`

| ファイル | 役割 |
|---|---|
| `scan_bus.py` | Torqueへ触れず、IDとモデル番号を探索 |
| `inspect_config.py` | 実機へ接続せずYAML設定を読込み・表示 |

### 2.11 `docs`

- `architecture.md`: 依存方向、制御モード、拡張点
- `interfaces.md`: ROSトピック、サービス、モード対応
- `safety.md`: 初回接続順序、安全機能、別途必要な設備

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
- `lower_limit` / `upper_limit`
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
  /servo_node/start_servo \
  std_srvs/srv/Trigger \
  "{}"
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
- `/servo_node/start_servo`を呼んだ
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
