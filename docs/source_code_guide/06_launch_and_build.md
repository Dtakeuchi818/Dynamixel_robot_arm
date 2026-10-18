# 6. launch、実機設定、ビルド定義詳解

この章では、個別ノードを実用構成へ組み立てるlaunchファイル、leader／follower実機YAML、ROS 2パッケージの登録ファイルを説明します。

起動コマンドと全引数の一覧はリポジトリ直下の[`README.md`](../../README.md)にまとめています。この章ではlaunchのPythonコードが何を生成するかを追います。

## `dynamixel_arm_bringup/launch/follower.launch.py`

フォロワー実機、制御権管理、ros2_control、TF生成を一括起動する中心launchです。

### LaunchConfiguration

```python
config_file = LaunchConfiguration("config_file")
use_fake = LaunchConfiguration("use_fake_transport")
use_simulator = LaunchConfiguration("use_simulator")
simulator_config_file = LaunchConfiguration("simulator_config_file")
simulator_speed_scale = LaunchConfiguration("simulator_speed_scale")
initial_mode = LaunchConfiguration("initial_mode")
```

`LaunchConfiguration`はPython実行時に即値を読むのではなく、launch展開時に引数値へ置換されるsubstitutionです。

### パッケージ共有ファイルのパス

`FindPackageShare`と`PathJoinSubstitution`で、インストール済みpackage shareにある次のファイルを参照します。

```text
dynamixel_arm_description/urdf/arm.urdf.xacro
dynamixel_arm_description/config/controllers.yaml
```

ソースツリーの絶対パスへ依存しないため、colcon install後にも動きます。

### xacroから`robot_description`を生成

```python
Command([
    "xacro ", description_file,
    " use_ros2_control:=true",
    " command_topic:=/follower/commands/ros2_control",
    " state_topic:=/follower/hardware/joint_states",
])
```

launch時にxacroコマンドを実行し、展開後XMLをROSパラメータ`robot_description`にします。`ParameterValue(..., value_type=str)`はXMLをYAML値として再解釈せず文字列のまま渡します。

### 起動するNode群

#### 1. `motor_io_node`または`joint_command_simulator`

`use_simulator=false`では`UnlessCondition`により`motor_io_node`をnamespace `/follower`で起動し、config pathとFake選択を渡します。`use_simulator=true`では`IfCondition`により`joint_command_simulator`へ差し替え、config pathと速度倍率を渡します。両者は同じhardware topicを使用しますが、同時には起動しません。

#### 2. `mode_manager`

同じnamespaceで、launch引数`initial_mode`を渡します。`/follower/control_mode`、各serviceを提供します。

#### 3. `command_router`

状態入力を`hardware/joint_states`、最終出力を`hardware/joint_commands`に明示します。同じnamespaceなので実際は`/follower/...`です。

#### 4. `ros2_control_node`

`controller_manager`実行ファイルへ`robot_description`と`controllers.yaml`を渡します。namespaceによりcontroller service／actionも`/follower`下へ入ります。

#### 5. `robot_state_publisher`

同じURDFを受け取り、`joint_states`を絶対名`/follower/joint_states`へremapします。関節状態とURDFから各リンクのTFを計算します。

#### 6～8. controller spawner

実コードの`nodes`リストには3個のspawnerがあるため、合計Node actionは8件です。

```text
joint_state_broadcaster
arm_controller
gripper_controller
```

すべて`/follower/controller_manager`へ接続します。`arm_forward_position_controller`は定義済みですが起動しません。

### launch引数宣言

`config_file`の既定値はbringup package内の`follower.example.yaml`です。`use_fake_transport=false`、`use_simulator=false`、`simulator_config_file=config/simulator.yaml`、`simulator_speed_scale=1.0`、`initial_mode=HOLD`が既定です。シミュレータNodeにはROSパラメータYAMLを先に、launch引数によるconfig pathと速度倍率を後に渡すため、後者が同名値を上書きします。

`LaunchDescription`へDeclareLaunchArgumentを先に、Node群を後に展開して返します。

## `leader.launch.py`

Torque OFF・read-onlyのリーダーを起動します。

### xacro設定

```python
Command(["xacro ", description_file,
         " use_ros2_control:=false prefix:=leader_"])
```

リーダーはMoveIt controllerで動かさないためros2_controlを含めません。リンク名には`leader_` prefixを付け、フォロワーTFとの名前衝突を避けます。

### `motor_io_node`

namespace `/leader`で起動し、`state_topic`を`joint_states`へ設定します。leader YAMLの`read_only: true`によりcommand subscriberは作られず、接続後Torque OFFになります。

### 任意の`robot_state_publisher`

`publish_tf`引数がtrueのときだけ、`IfCondition`によりリーダーのTFを生成します。既定falseなのは、通常の教示収録では角度だけで足り、2台分のTF構成を必須にしないためです。

引数はleader config、Fake選択、TF発行選択の3つです。

## `leader_follower.launch.py`

既存launchをincludeして2台を組み合わせます。

### follower include

`follower.launch.py`へ`follower_config`を渡し、初期モードを`LEADER_FOLLOWER`に固定します。このためmapperの`commands/leader`がCommandRouterを通過できます。

### leader include

`leader.launch.py`へ`leader_config`を渡します。Fakeやpublish_tfは子launchの既定値のままです。

### mapper Node

`leader_follower_mapper`をroot namespaceで起動し、mapping fileと`require_deadman`を渡します。boolを文字列のまま渡さず、`ParameterValue(..., value_type=bool)`でROS boolへ変換します。

launch引数は2台のconfig、mapping file、deadman必須化です。既定mappingはcontrol packageのexample YAMLです。

## `lerobot_ready.launch.py`

データ収集のためleaderとfollowerを独立起動します。

- followerは`HOLD`で開始
- leaderはread-onlyで状態を発行
- `LeaderFollowerMapper`は起動しない

LeRobot側が`/leader/joint_states`をaction教師データとして読み、カメラと`/follower/joint_states`をobservationとして同期収録し、必要なときだけArmClientで`LEROBOT`制御権を取得する想定です。

現launchは子launchへconfig pathやFake引数を転送する独自引数を宣言していません。そのため既定ファイル以外を使う柔軟性を高める場合は、`follower_config`等を追加する拡張候補です。

## `keyboard_servo.launch.py`

次の4要素をinclude／起動します。

```text
follower.launch.py（initial_mode=MOVEIT_SERVO）
move_group.launch.py
servo.launch.py
keyboard_servo node（keyboard.yaml）
```

`emulate_tty=True`により、launch配下のキーボードノードにも端末相当のstdin／表示を与えます。

このlaunch自身は引数を宣言せず、follower子launchにはinitial_modeだけを渡します。実機configやFake選択を親から変えたい場合は、明示的な引数転送を追加する必要があります。

MoveIt Servoだけでも運動学設定を持ちますが、planning scene等のためmove_groupも一緒に起動しています。

## `keyboard_simulator.launch.py`

実機なしの可視化に必要な構成を1つにまとめます。

1. `follower.launch.py`へ`use_simulator=true`、`initial_mode=MOVEIT_SERVO`、速度倍率を渡す。
2. `move_group.launch.py`と`servo.launch.py`をincludeする。
3. `start_keyboard=true`なら、設定YAML付きのkeyboard nodeを起動する。
4. `simulation_visualizer`を起動する。
5. `use_rviz=true`なら`keyboard_simulator.rviz`でRViz2を起動する。
6. `auto_start_servo=true`なら、3秒後に`ros2 service call /servo_node/switch_command_type`を別processで実行する。

Servo開始を`TimerAction`で少し遅らせるのは、servo nodeのservice生成前にCLIを開始しないためです。ROS CLIはserviceが利用可能になるまで待ち、成功後に終了します。

公開引数はアームconfig、シミュレータparameter config、RViz／keyboard／Servo自動開始の有無、シミュレータ速度倍率です。launch配下へstdinが渡らない環境では`start_keyboard=false`とし、別ターミナルでkeyboard nodeを実行します。

## `gamepad_servo.launch.py`

キーボード版と同様にfollower、move_group、servoを起動し、さらに次を加えます。

```text
joy/joy_node                OSのjoystick event → sensor_msgs/Joy
dynamixel_arm_teleop/gamepad_servo + dualshock4.yaml
```

gamepad nodeがJoyをTwist／JointJogへ変換します。joy deviceの指定などは現launchに引数化されていないため、複数gamepadや特定`/dev/input/jsN`を使う場合はjoy node parameterの追加候補です。

## `dynamixel_arm_description/launch/display.launch.py`

MoveItとros2_controlを起動せず、既に発行されている関節状態をRViz2で表示します。

1. xacroを`use_ros2_control:=false`で展開する。
2. `robot_state_publisher`へrobot_descriptionを渡す。
3. `/joint_states`をlaunch引数`joint_states_topic`へremapする。
4. `use_rviz=true`のときだけRViz2を設定ファイル付きで起動する。

既定の関節状態は`/follower/joint_states`です。Fixed FrameはRViz設定の`base_link`です。

実機なしの表示確認では`use_joint_state_publisher:=true`を指定すると、`joint_state_publisher`が同じトピックへ全関節0 radの模擬状態を配信します。既定値は`false`です。実機の状態配信と同時には有効にしません。

## MoveIt launch

`dynamixel_arm_moveit_config/launch/move_group.launch.py`と`servo.launch.py`のコード構造は[04_description_and_moveit.md](04_description_and_moveit.md#moveit-launchコード)で詳しく説明しています。

bringupとの違いは、MoveIt packageのlaunchが実機やcontrollerを勝手に起動せず、自分のサーバーだけを起動する点です。この分離により、必要なところだけMoveItを使えます。

## 実機YAML

### `follower.example.yaml`

大きく3ブロックです。

#### `arm`

```yaml
arm:
  name: follower
  role: follower
  read_only: false
  torque_on_activate: true
  bus_watchdog_ms: 200
```

書込み可能なフォロワーとして、現在位置をGoalへコピーした後Torque ONします。Watchdogは200 msです。

#### `bus`

```yaml
bus:
  port: /dev/ttyUSB0
  baudrate: 3000000
  protocol_version: 2.0
  read_timeout_ms: 20
```

USBシリアルportと全モータ共通baudrateを指定します。`read_timeout_ms`は現Transportでまだ利用されていない予約設定です。

#### `joints`

7件の順序付きリストです。各項目はcoreの`JointConfig`へ変換されます。

- `name`: 全システム共通の関節名
- `id`: 同一bus内で一意なDynamixel ID
- `model`: 人間向け機種名。現コードは制御分岐に未使用
- `expected_model_number`: 起動時照合。`null`なら照合を省略
- `direction`: 関節正方向。±1のみ
- `zero_position_raw`: 関節角0 radに対応するエンコーダ値
- `gear_ratio`: モータ回転／関節回転
- `lower_limit_deg`, `upper_limit_deg`: 書込み直前の位置制限[deg]。読み込み時にradへ変換
- `lower_limit`, `upper_limit`: 従来互換の位置制限[rad]。deg形式と混在不可
- `velocity_limit`: MotorIoNodeの1周期変化制限[rad/s]
- `max_command_step`: 1メッセージで変えてよい最大角[rad]
- `effort_per_ampere`: 電流Aからeffort推定値への係数

exampleでは1～3軸にXM540、4～6軸とgripperにXM430を書いていますが、型番やControl Table適合性は実機で確定します。

### `leader.example.yaml`

構造は同じですが、安全上重要な差があります。

```yaml
role: leader
read_only: true
torque_on_activate: false
bus_watchdog_ms: 0
port: /dev/ttyUSB1
```

手で動かすためTorque OFF、書込み禁止です。core設定検査、DynamixelBus、MotorIoNodeの3層がこの方針を反映します。

関節名はフォロワーと同じにし、別namespaceで区別します。これによりleader-to-follower mappingやLeRobot datasetの対応が単純になります。

### `simulator.yaml`

`joint_command_simulator`ノード用の通常のROSパラメータYAMLです。namespaceに依存せず適用できるようルートキーを`/**`とし、このファイル自体はシミュレータNodeだけへ渡します。状態更新50 Hz、速度倍率1.0、最大時間刻み0.1秒、標準7関節の非特異な初期姿勢を定義します。`initial_positions`の順序と要素数はアームYAMLの`joints`に一致させます。速度倍率は通常launch引数が後から上書きします。

### 空の設定ディレクトリ

`config/arms/`、`config/calibration/`、`config/profiles/`は、将来次を分離して置くためのディレクトリです。

- `arms/`: 個体別leader／follower設定
- `calibration/`: 原点や対応付けの校正結果
- `profiles/`: 速度、安全性、用途別のparameter profile

現時点で実行コードから自動探索されるわけではありません。ファイルを追加した場合はlaunch引数で指定するか、将来ローダを実装します。

## Pythonパッケージの`setup.py`

対象は次の6パッケージです。

```text
dynamixel_arm_core
dynamixel_arm_driver
dynamixel_arm_control
dynamixel_arm_teleop
dynamixel_arm_api
dynamixel_arm_tools
```

### 共通ブロック

```python
setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=("test",)),
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
    ],
    install_requires=["setuptools", ...],
    ...
)
```

- `find_packages`: Python moduleディレクトリを収集
- ament resource marker: ROS 2 package indexへ登録
- `package.xml`: install先shareへ配置
- `install_requires`: Python packaging上の依存
- version、maintainer、license: package metadata

controlとteleopは`glob("config/*.yaml")`をdata_filesへ加え、設定YAMLもinstallします。

### console scripts

| パッケージ | 実行名 → Python関数 |
|---|---|
| driver | `motor_io_node` → `motor_io_node:main` |
| driver | `joint_command_simulator` → `joint_command_simulator:main` |
| control | `mode_manager`, `command_router`, `leader_follower_mapper` |
| teleop | `keyboard_servo`, `gamepad_servo` |
| tools | `scan_bus`, `inspect_config`, `simulation_visualizer` |

この定義があるため、実行ファイルへchmodしたり直接Python pathを指定せず、`ros2 run <package> <executable>`で起動できます。

coreとapiはライブラリなのでconsole scriptを持ちません。

### `setup.cfg`

```ini
[develop]
script_dir=$base/lib/<package>
[install]
install_scripts=$base/lib/<package>
```

ROS 2が期待する`install/<package>/lib/<package>`へconsole scriptを配置します。各Python packageでpackage名だけが異なります。

## CMakeパッケージ

### description、bringup、MoveIt config

これらはコンパイルするC++コードを持たず、ディレクトリをshareへinstallします。

```cmake
find_package(ament_cmake REQUIRED)
install(DIRECTORY ... DESTINATION share/${PROJECT_NAME})
ament_package()
```

- description: `urdf config meshes rviz launch`
- bringup: `config launch`
- moveit config: `config launch`

xacroやlaunchが`FindPackageShare`で見つかるのは、このinstall指定によります。

### interfaces

interfacesだけは`.msg`／`.srv`から言語別コードを生成します。詳細は[02_driver_and_interfaces.md](02_driver_and_interfaces.md#インターフェース生成ブロック)を参照してください。

## `package.xml`

全パッケージ共通で名前、version、description、maintainer、Apache-2.0 license、build typeを宣言します。

### build type

- Python package: `ament_python`
- データ／interface package: `ament_cmake`

### 依存の読み方

- `buildtool_depend`: build system自体
- `build_depend`: interface生成などbuild時に必要
- `exec_depend`: 起動時／import時に必要
- `depend`: buildとexec双方で必要

たとえばdriverは`rclpy`、`sensor_msgs`、`diagnostic_msgs`、`std_msgs`、`dynamixel_arm_core`へ実行時依存します。bringupは自分が起動するcontroller、description、driver、MoveIt、teleop等へ依存します。

`package.xml`はrosdepがOS package依存を解決する情報でもあります。一方、`setup.py install_requires`はpip/setuptools側の情報です。ROS package依存は両方の役割を意識して記載します。

## launch合成時の注意点

### namespaceと絶対topic

相対名`hardware/joint_states`はnamespaceを受けますが、先頭`/`付きの`/follower/joint_states`は受けません。include構成を変更するときは、この違いを確認します。

### include引数は自動転送されない

親launchの引数は、`launch_arguments={...}.items()`で明示したものだけが子launchへ渡ります。現在のkeyboard／gamepad launchはfollower configやFake選択を公開していないため、必要なら親側にもDeclareLaunchArgumentを追加します。

### 起動順と利用可能待ち

launchのNode列挙順は、サービス準備完了を厳密には保証しません。controller spawnerはcontroller_managerを待つ機能を持ちますが、独自ノード間でより厳密なactivate順序が必要ならLifecycle Nodeやevent handlerを追加します。

### 現在の実装範囲

この構成には、コード追加用の境界はありますが、次はまだ専用実装を持ちません。

- camera driverと画像時刻同期
- LeRobot dataset recorder／VLA学習スクリプト本体
- 自動校正wizardと校正結果保存
- 温度／電圧／電流の閾値停止ノード
- hardware emergency stop入力
- rosbag記録・replay node
- `SetControlMode`を使う公開Python APIメソッド
- Lifecycleによるdriver configure／activate／deactivate

これらを追加するときも、実機通信はcore／driver、指令競合はcontrol、外部統合はapiという既存の責務境界を保つと再利用しやすくなります。

## ソースファイルから実行ファイルになるまで

最後に、Pythonノードを例にbuildから起動までの対応をまとめます。

```text
src/dynamixel_arm_driver/dynamixel_arm_driver/motor_io_node.py
  ↓ setup.pyのfind_packages
Python moduleとしてinstall
  ↓ setup.pyのconsole_scripts
install/.../lib/dynamixel_arm_driver/motor_io_node
  ↓ ament resource marker + package.xml
ROS 2 package indexから発見
  ↓ ros2 run または launch Node(package=..., executable=...)
MotorIoNode.main()を実行
```

CMake型packageのYAML、URDF、launchは`install(DIRECTORY ...)`でshareへ入り、`FindPackageShare`がそのinstall先を解決します。したがってソースを変更した後は原則colcon buildとsetup scriptのsourceが必要です。具体的コマンドはルートREADMEを参照してください。
