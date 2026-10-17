# 4. ロボット記述、ros2_control、MoveIt詳解

この章では、実機の形と関節構造を定義する`dynamixel_arm_description`と、運動計画／Servoを設定する`dynamixel_arm_moveit_config`を説明します。

通信ドライバは関節名と角度だけを扱います。一方、この層は「各関節を動かすと手先が空間内でどう動くか」「何と衝突するか」「どのcontrollerへ軌道を送るか」を担当します。

## `arm.urdf.xacro`

URDFはリンクと関節から成るロボットの木構造です。xacroを使い、引数、変数、macro、条件分岐を加えています。

### 先頭のxacro引数

```xml
<xacro:arg name="prefix" default=""/>
<xacro:arg name="use_ros2_control" default="true"/>
<xacro:arg name="command_topic" default="/follower/commands/ros2_control"/>
<xacro:arg name="state_topic" default="/follower/hardware/joint_states"/>
```

- `prefix`: リンク名の接頭辞。リーダーのTFを`leader_base_link`などに分離するために使用
- `use_ros2_control`: `<ros2_control>`ブロックを含めるか
- `command_topic`: topic-based hardware interfaceの出力先
- `state_topic`: topic-based hardware interfaceの入力元

続いて`arm_ros2_control.xacro`をincludeします。includeしただけではhardware定義は展開されず、末尾でmacroを呼んだときだけ入ります。

### 仮寸法プロパティ

```xml
<xacro:property name="base_height" value="0.10"/>
<xacro:property name="base_width" value="0.16"/>
<xacro:property name="base_depth" value="0.16"/>
<xacro:property name="link_1_length" value="0.16"/>
...
```

リンク長は関節原点と表示形状の両方に使います。現値は仮値です。CAD値へ置換するときは、単に円柱長を変えるだけでなく、各jointの`origin xyz/rpy`、回転軸`axis`、質量、重心、慣性、collision形状も実機に合わせます。

### `simple_link` macro

```xml
<xacro:macro name="simple_link" params="name length radius mass">
  <link name="${name}">
    <visual>...</visual>
    <collision>...</collision>
    <inertial>...</inertial>
  </link>
</xacro:macro>
```

6本の腕リンクに共通する円柱形状を生成します。

- `visual`: RViz2などに表示する見た目
- `collision`: MoveItが衝突計算に使う形状
- `inertial`: 質量、重心、慣性。動力学計算やシミュレーションで使用

円柱の原点を`z=length/2`に置くため、リンク座標原点から+Z方向へ伸びます。慣性値`0.01`は仮値で、実CADの質量特性へ置き換える必要があります。

### baseと6リンク

`base_link`は固定基準となる直方体です。X、Y、Z方向の寸法はそれぞれ`base_width`、`base_depth`、`base_height`で指定します。原点は台座底面中央にあり、表示形状、衝突形状、重心は+Z方向へ`base_height / 2`移動しています。`joint_1`は台座上面の`z=base_height`にあります。続く`xacro:simple_link`呼出しで`link_1`～`link_6`を作ります。`prefix`はリンク名に付きますが、後述の可動joint名には付きません。このためリーダーのTF表示を有効にする場合、リンク名とjoint名のprefix方針を実際の`JointState`名と合わせて再確認する必要があります。

### 6個の回転関節

各jointは次の4要素を持ちます。

```xml
<joint name="joint_2" type="revolute">
  <parent link="...link_1"/>
  <child link="...link_2"/>
  <origin xyz="0 0 ${link_1_length}"/>
  <axis xyz="0 1 0"/>
  <limit lower="-2.0" upper="2.0" velocity="1.0" effort="12.0"/>
</joint>
```

- `parent`／`child`: 木構造の前後リンク
- `origin`: 親リンク座標における関節位置と姿勢
- `axis`: 回転軸ベクトル
- `limit`: 位置下限、上限、速度、effort制限

現在の軸構成は、joint 1がZ、joint 2と3がY、joint 4がX、joint 5がY、joint 6がZです。これは一般化した仮構成なので、実機の軸方向と符号へ合わせる必要があります。

URDFのlimit、MoveItの`joint_limits.yaml`、実機YAMLのlower／upper／velocityには同種の値が存在します。最終的な実機保護はcoreのYAMLですが、計画時点で無効な姿勢を生成しないよう三者を整合させます。

### `tool0`とグリッパ

`tool0`は6軸先端に固定された、手先計画の基準フレームです。`link_6`から`link_6_length`だけ先に置かれます。

`gripper_link`は箱形状で表し、`gripper_joint`を1自由度のrevolute jointとして`tool0`へ接続します。現状は二指グリッパの機構を詳細に表したものではなく、0～1 radの単一関節モデルです。実際に平行開閉する機構なら、finger link、mimic joint、実開口量との変換を追加できます。

### ros2_controlの条件展開

末尾は次の条件ブロックです。

```xml
<xacro:if value="$(arg use_ros2_control)">
  <xacro:arm_ros2_control
    name="DynamixelArmSystem"
    command_topic="$(arg command_topic)"
    state_topic="$(arg state_topic)"/>
</xacro:if>
```

RViz2表示やリーダーTFだけならfalseにし、controller_managerを起動するフォロワーではtrueにします。ロボット形状とhardware接続設定を同じxacroから用途別に生成できます。

## `arm_ros2_control.xacro`

### macroとhardware plugin

```xml
<ros2_control name="${name}" type="system">
  <hardware>
    <plugin>topic_based_ros2_control/TopicBasedSystem</plugin>
    <param name="joint_commands_topic">${command_topic}</param>
    <param name="joint_states_topic">${state_topic}</param>
  </hardware>
  ...
</ros2_control>
```

通常のros2_control hardware pluginが直接シリアル通信する代わりに、topic-based pluginでPythonドライバとつなぎます。

```text
MotorIoNode --hardware/joint_states--> TopicBasedSystem
MotorIoNode <--commands/ros2_control--- TopicBasedSystem
```

これによりDynamixel SDK処理はPython側へ保ちつつ、MoveItからは標準のJointTrajectoryControllerに見えます。使用する`topic_based_ros2_control`の版によってplugin名やパラメータ名が異なる可能性があるため、導入版の仕様確認が必要です。

### command／state interface

7関節を明示列挙し、各関節に次を宣言します。

```xml
<command_interface name="position"/>
<state_interface name="position"/>
<state_interface name="velocity"/>
<state_interface name="effort"/>
```

指令は位置のみ、観測は位置・速度・effortです。明示列挙は長くなりますが、ROS 2ディストリビューション間のxacro macro展開差を避け、インターフェース構造を確認しやすくしています。

## description設定

### `config/controllers.yaml`

`controller_manager`は50 Hzで更新され、3種類のcontrollerと1 broadcasterを定義します。

`joint_state_broadcaster`はhardware state interfaceを標準`JointState`として発行します。

`arm_controller`は6軸用`JointTrajectoryController`です。

```yaml
joints: [joint_1, ..., joint_6]
command_interfaces: [position]
state_interfaces: [position, velocity]
allow_partial_joints_goal: false
```

MoveItから時間付き軌道を受け取り、6軸すべてを位置指令へ展開します。部分軌道は拒否します。

`arm_forward_position_controller`は6軸へ直接位置配列を送るための定義ですが、現行`follower.launch.py`ではspawnerを起動していません。将来Servo出力形式をFloat64MultiArray等へ変える場合の候補です。

`gripper_controller`は`GripperActionController`で、1個の`gripper_joint`をactionとして扱います。許容誤差0.02、最大effort 3.0、監視20 Hzです。

### `config/joint_limits.yaml`

description側の関節位置・最大速度一覧です。コメントどおりURDFと二重管理なので、実機確定時は同じ値へ更新します。現行launchがこのファイルを直接読み込む経路はなく、参照／生成用の設定です。

### `rviz/follower.rviz`

RViz2の初期画面を定義します。

- Displays panelを表示
- XY平面のGridを有効化
- `/robot_description`のRobotModelを表示
- Fixed Frameを`base_link`に設定
- 背景を濃い灰色に設定
- Interact、MoveCamera、Select toolを有効化
- Orbit viewを距離1.2 m、初期Pitch／Yaw付きで設定
- ウィンドウサイズ1280×800

このファイルは見た目だけを定義し、関節状態topicの変換は`robot_state_publisher`が担当します。

### `rviz/keyboard_simulator.rviz`

実機なしキーボード確認用の表示設定です。RobotModelはnamespace付きの`/follower/robot_description`を読み、Fixed Frameを`base_link`にします。

全リンクのTF座標軸、特に大きく表示した`tool0` Axes、`/follower/simulator/markers`のMarkerArrayをRobotModelへ重ねます。MarkerArrayには手先球、軌跡、並進／回転指令矢印、関節指令値が含まれます。Orbit viewはアーム全体を見渡せる距離と注視点から開始します。

## `arm.srdf`

URDFが物理構造を表すのに対し、SRDFはMoveIt向けの意味構造を表します。

### planning group

```xml
<group name="arm">
  <chain base_link="base_link" tip_link="tool0"/>
</group>
<group name="gripper">
  <joint name="gripper_joint"/>
</group>
```

`arm`はbaseからtool0までの6軸chain、`gripper`はグリッパ関節だけです。MoveIt Servoの`move_group_name: arm`もこの名前を参照します。

### named stateとend effector

`home`は6軸すべて0 radの名前付き姿勢です。実機で安全なホーム姿勢になるか確認し、必要なら値を変更します。

`end_effector`は`tool0`に`gripper` groupが付くことをMoveItへ伝えます。

### disable collisions

隣り合うリンクは構造上常に近接／接触するため、隣接ペアの衝突判定を除外します。現リストは隣接リンクだけです。形状確定後、MoveIt Setup Assistantで自己衝突行列を再生成すると、到達し得ないリンク組なども適切に除外できます。

## MoveIt設定YAML

### `kinematics.yaml`

`arm` groupの逆運動学にKDL pluginを使います。

```yaml
kinematics_solver_search_resolution: 0.005
kinematics_solver_timeout: 0.05
kinematics_solver_attempts: 3
```

探索刻み、1回のtimeout、試行回数です。6軸形状や特異姿勢によって解けにくい場合に調整します。

### `joint_limits.yaml`

MoveIt側の速度・加速度制限です。URDFの最大値以下にして、計画軌道を保守的に制限できます。1～3軸は0.7 rad/s・1.0 rad/s²、4～6軸は1.0 rad/s・1.5 rad/s²、グリッパは1.0 rad/s・2.0 rad/s²の例です。

実機YAMLにも`velocity_limit`があります。MoveIt側は計画生成、実機YAMLはドライバの1周期変化制限に使われます。

### `ompl_planning.yaml`

OMPLの`RRTConnect`をarm groupに使用します。

request adapterは、constraint frame解決、workspace bounds、開始姿勢の関節範囲、開始姿勢の衝突を検査します。response adapterは、時間最適化、解の検証、軌道表示を行います。

`range: 0.0`はOMPL側の自動設定を使う指定です。`start_state_max_bounds_error: 0.1`は開始状態が制限からわずかに外れた場合の許容量です。

### `moveit_controllers.yaml`

MoveItが計画結果をどのROS actionへ送るかを定義します。

```text
arm group
  → /follower/arm_controller/follow_joint_trajectory
  → JointTrajectoryController

gripper group
  → /follower/gripper_controller/gripper_cmd
  → GripperActionController
```

controller名に`follower_`を付けていますが、実際のaction namespaceは絶対名で明示しています。`joints`一覧はcontroller側と一致させます。

### `servo.yaml`

MoveIt Servoは、短周期のTwistまたはJointJogを関節軌道へ変換します。

#### 入力値とスケール

```yaml
command_in_type: speed_units
scale:
  linear: 0.15
  rotational: 0.4
  joint: 0.5
```

入力を速度単位として扱い、Cartesian並進、回転、関節指令へスケールを掛けます。teleop側にも速度係数があるため、実際の応答は両方の設定に影響されます。

#### 座標系とgroup

```yaml
planning_frame: base_link
move_group_name: arm
ee_frame_name: tool0
robot_link_command_frame: tool0
```

逆運動学を解くgroup、手先frame、指令を解釈するframeをSRDF／URDF名へ結びます。

#### 更新周期とtimeout

`publish_period: 0.02`は50 Hz出力、`incoming_command_timeout: 0.15`は入力が止まったと判断する時間です。停止時は4件のhalt messageを送り、下流が停止指令を受け取る可能性を高めます。

#### 出力

```yaml
command_out_type: trajectory_msgs/JointTrajectory
command_out_topic: /follower/arm_controller/joint_trajectory
```

Servo出力は直接Dynamixelへ行かず、6軸controllerへ送られます。controllerが位置command interfaceへ変換し、topic-based ros2_controlからCommandRouterへ届きます。

位置と速度を出力し、加速度は出力しません。入力topicの`~`はservo nodeの名前空間に展開され、既定では`/servo_node/delta_twist_cmds`と`/servo_node/delta_joint_cmds`になります。

#### 安全関連

- `check_collisions: true`: 衝突監視を有効化
- `collision_check_rate: 10.0`: 10 Hzで衝突確認
- 自己衝突近接閾値0.01、scene衝突近接閾値0.02
- 特異点低速化閾値15、hard stop閾値30
- 関節limit margin 0.1
- joint mode停止時に全関節をhalt
- Butterworth filterで出力を平滑化

単位や閾値の解釈は導入したMoveIt Servo版と照合して調整します。

## MoveIt launchコード

### `move_group.launch.py`

まず`ament_index`からdescription packageのshareパスを取得します。`MoveItConfigsBuilder`で次を束ねます。

```python
MoveItConfigsBuilder("dynamixel_arm", package_name="dynamixel_arm_moveit_config")
  .robot_description(arm.urdf.xacro)
  .robot_description_semantic(config/arm.srdf)
  .robot_description_kinematics(config/kinematics.yaml)
  .trajectory_execution(config/moveit_controllers.yaml)
  .planning_pipelines(pipelines=["ompl"])
```

`to_moveit_configs()`が生成した辞書を`moveit_ros_move_group/move_group`ノードへ渡します。`joint_states`を`/follower/joint_states`へremapし、フォロワー実機の現在姿勢を計画開始状態に使います。

このlaunchはMoveItのサーバーだけを起動し、実機driverやcontroller_managerは起動しません。役割を分離しているため、シミュレーションや別hardwareへも組み合わせられます。

### `servo.launch.py`

`_load_yaml()`はServo YAMLをUTF-8で読み、ROSパラメータ辞書として返します。

`generate_launch_description()`はURDF、SRDF、kinematicsを`MoveItConfigsBuilder`で組み、`servo.yaml`を追加して`moveit_servo/servo_node_main`を起動します。ノード名を`servo_node`に固定するため、YAML内の`~` topicとteleopの既定topicが一致します。

このlaunchもmove_group、ros2_control、実機driverを起動しません。bringup側の複合launchが必要な要素を組み合わせます。

## MoveItを通る指令の全経路

### キーボードCartesian操作

```text
キー W
→ TwistStamped(+X)
→ /servo_node/delta_twist_cmds
→ MoveIt Servo（IK、制限、衝突、特異点処理）
→ /follower/arm_controller/joint_trajectory
→ JointTrajectoryController
→ topic_based_ros2_control
→ /follower/commands/ros2_control
→ CommandRouter（MOVEIT_SERVO時だけ通過）
→ /follower/hardware/joint_commands
→ MotorIoNode
→ Dynamixel
```

### 計画実行

```text
MoveItクライアントの目標姿勢
→ move_group（IK、OMPL、衝突検査、時間付け）
→ /follower/arm_controller/follow_joint_trajectory
→ JointTrajectoryController
→ 以降は同じ実機経路
```

リーダー追従とLeRobotはMoveItを通りません。そのため低遅延で単純ですが、MoveItの自己衝突・環境衝突・特異点監視も受けません。必要に応じて各モード用の安全監視を別途追加する設計です。
