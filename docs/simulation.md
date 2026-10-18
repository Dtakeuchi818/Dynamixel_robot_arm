# 実機なしキーボード可視化

`keyboard_simulator.launch.py`を使用すると、Dynamixel、U2D2、モータ電源を接続せずに、キーボードからMoveIt Servoへ送った指令をRViz2上で確認できます。

この機能は物理シミュレーションではありません。最終関節位置指令へ速度制限付きで追従する簡易シミュレータです。通信経路、関節名、MoveIt Servo、ros2_control、CommandRouter、TF、RViz表示の結合確認を目的とします。

## 確認できる範囲

```text
キーボード
  ↓ TwistStamped / JointJog
MoveIt Servo
  ↓ JointTrajectory
JointTrajectoryController
  ↓ /follower/commands/ros2_control
CommandRouter
  ↓ /follower/hardware/joint_commands
JointCommandSimulator
  ↓ /follower/hardware/joint_states
joint_state_broadcaster
  ↓ /follower/joint_states
robot_state_publisher
  ↓ /tf
RViz2
```

確認できるものは次のとおりです。

- キーボードのCartesian／関節速度入力
- MoveIt Servoの逆運動学、関節制限、衝突・特異点監視
- ros2_controlとCommandRouterを通る最終位置指令
- YAMLに設定した関節範囲と速度上限
- 関節状態から生成されるRobotModelとTF
- 手先位置、手先軌跡、Cartesian速度指令、関節指令値

確認できないものは次のとおりです。

- モータ電流、温度、電圧、Dynamixel通信
- 重力、慣性、摩擦、バックラッシュ、弾性
- 実機の速度制御性能や位置追従誤差
- 接触力、把持力、衝突時の物理反力

これらが必要な場合はGazeboなどの物理シミュレータ、または安全対策を行った実機試験へ進みます。

## ビルド

ワークスペースのルートで通常どおりビルドします。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

## 基本起動

```bash
ros2 launch dynamixel_arm_bringup keyboard_simulator.launch.py
```

このlaunchは次をまとめて起動します。

- 簡易関節シミュレータ
- ModeManagerとCommandRouter
- ros2_controlと各controller
- robot_state_publisher
- move_group
- MoveIt Servo
- キーボード入力ノード
- 補助Marker発行ノード
- RViz2
- MoveIt Servo開始サービスの自動呼出し

`use_simulator:=true`が内部で固定されるため、`follower.example.yaml`に実在するシリアルポート名が書かれていてもポートは開きません。YAMLから使うのは関節名、上下限、速度上限などです。

標準7関節構成では、MoveIt Servoが全軸0 radの特異姿勢から始まることを避けるため、`[0.0, -0.5, 0.8, 0.0, -0.3, 0.0, 0.0]` radから開始します。シミュレータノードの`initial_positions`パラメータで変更でき、要素順は設定YAMLの`joints`順です。

## キーボード入力を別ターミナルに分ける

ROS 2 launchを実行する端末やIDEによっては、launch配下のプロセスへキー入力が渡らない場合があります。その場合は、キーボードノードをlaunchから外します。

ターミナル1:

```bash
ros2 launch dynamixel_arm_bringup keyboard_simulator.launch.py \
  start_keyboard:=false
```

ターミナル2:

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
ros2 run dynamixel_arm_teleop keyboard_servo \
  --ros-args \
  --params-file "$(ros2 pkg prefix --share dynamixel_arm_teleop)/config/keyboard.yaml"
```

キー割当は次のとおりです。

| キー | 動作 |
|---|---|
| `W` / `S` | base_linkのX正負方向 |
| `A` / `D` | base_linkのY正負方向 |
| `R` / `F` | base_linkのZ正負方向 |
| `U` / `O` | Roll正負方向 |
| `I` / `K` | Pitch正負方向 |
| `J` / `L` | Yaw正負方向 |
| `M` | Cartesian／Jointモード切替 |
| `1`～`6` | Jointモードで操作する関節を選択 |
| `+` / `-` | 選択関節を正逆方向へ動かす |
| Space | ゼロ指令 |
| `Q` | キーボードノードを終了 |

## launch引数

| 引数 | 型 | 既定値 | 説明 |
|---|---|---|---|
| `config_file` | path | `follower.example.yaml` | 関節名、範囲、速度上限を読む設定 |
| `use_rviz` | bool | `true` | RViz2を起動する |
| `start_keyboard` | bool | `true` | launch内でキーボードノードを起動する |
| `auto_start_servo` | bool | `true` | 3秒後に`/servo_node/switch_command_type`を呼ぶ |
| `simulator_config_file` | path | `simulator.yaml` | 初期姿勢、更新周期、最大時間刻みを記載したROSパラメータYAML |
| `simulator_speed_scale` | float | `1.0` | YAMLの`velocity_limit`に掛ける速度倍率 |

例として半分の速度で動かす場合は次のようにします。

```bash
ros2 launch dynamixel_arm_bringup keyboard_simulator.launch.py \
  simulator_speed_scale:=0.5
```

Servo開始を手動で行う場合は次のようにします。

```bash
ros2 launch dynamixel_arm_bringup keyboard_simulator.launch.py \
  auto_start_servo:=false
```

別ターミナルから開始します。

```bash
ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"
```

初期姿勢などを変更する場合は、`src/dynamixel_arm_bringup/config/simulator.yaml`をruntime設定ディレクトリへコピーして編集し、絶対パスで指定します。

```bash
ros2 launch dynamixel_arm_bringup keyboard_simulator.launch.py \
  simulator_config_file:=$HOME/dynamixel_arm_ws/runtime_config/simulator.yaml
```

`initial_positions`はアームYAMLの`joints`と同じ順序・要素数で指定します。各値は起動時に対応関節の上下限へ制限されます。

## RViz2の表示内容

| 表示 | 色・形 | 意味 |
|---|---|---|
| `Simulated arm` | 灰色のRobotModel | 模擬現在角から生成したアーム姿勢 |
| `Link TF axes` | RGB座標軸 | 全リンクのTF。X=赤、Y=緑、Z=青 |
| `tool0 axes` | 大きいRGB座標軸 | 手先基準座標系 |
| `current_tool` | 緑色の球 | 現在のtool0位置 |
| `tool_path` | 青色の線 | 直近の手先移動軌跡 |
| `linear_command` | 赤色の矢印 | 最新の並進速度指令 |
| `angular_command` | 紫色の矢印 | 最新の角速度指令ベクトル |
| `command_values` | 白い文字 | 7関節の最終目標値[rad / deg] |

矢印はキー入力が止まって`command_timeout_sec`を超えると消えます。軌跡は直近500点を保持し、3 mm以上移動した点だけを追加します。

## 主なトピック

```bash
ros2 topic echo /servo_node/delta_twist_cmds
ros2 topic echo /follower/commands/ros2_control
ros2 topic echo /follower/hardware/joint_commands
ros2 topic echo /follower/applied_joint_command
ros2 topic echo /follower/hardware/joint_states
ros2 topic echo /follower/joint_states
ros2 topic echo /follower/simulator/markers
```

`/follower/applied_joint_command`には、関節範囲を適用した全関節の模擬目標値が入ります。`/follower/hardware/joint_states`は、その目標へ速度制限付きで近づく現在値です。

## シミュレータだけを使う

MoveIt Servoを使わず、別の入力元を確認する場合は`follower.launch.py`を直接起動できます。

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  use_simulator:=true \
  initial_mode:=LEROBOT
```

この場合もDynamixelへは接続しません。対応モードの指令topicへ`JointState`を送ると模擬状態が更新されます。

`use_fake_transport`との違いは次のとおりです。

- `use_fake_transport=true`: Dynamixelレジスタ読み書きコードの接続確認用。現在位置の物理追従は模擬しない
- `use_simulator=true`: 最終関節位置指令を現在関節状態へ追従させ、TF／RViz2表示を動かす

両方を同時に指定した場合は`use_simulator`が優先され、`motor_io_node`自体を起動しません。

## トラブルシューティング

### RViz2のアームが表示されない

次を確認します。

```bash
ros2 topic echo /follower/robot_description --once
ros2 topic hz /follower/joint_states
ros2 run tf2_ros tf2_echo base_link tool0
```

RViz2のFixed Frameが`base_link`、RobotModelのDescription Topicが`/follower/robot_description`であることも確認します。

### キーを押しても指令値が変化しない

まず入力topicを確認します。

```bash
ros2 topic echo /servo_node/delta_twist_cmds
```

何も出ない場合は`start_keyboard:=false`で再起動し、キーボードノードを操作用ターミナルから個別起動します。

入力はあるがServo出力がない場合は次を確認します。

```bash
ros2 service call /servo_node/switch_command_type moveit_msgs/srv/ServoCommandType "{command_type: 1}"
ros2 topic hz /follower/joint_states
ros2 control list_controllers --controller-manager /follower/controller_manager
```

`joint_state_broadcaster`、`arm_controller`、`gripper_controller`がactiveである必要があります。

### 指令値は変わるがRobotModelが追従しない

次の順に値を確認します。

```bash
ros2 topic echo /follower/hardware/joint_commands
ros2 topic echo /follower/applied_joint_command
ros2 topic echo /follower/hardware/joint_states
ros2 topic echo /follower/joint_states
```

`hardware/joint_commands`だけが空ならCommandRouterのモード、`applied_joint_command`以降が空ならシミュレータノード、`joint_states`だけが空ならros2_controlの状態を確認します。
