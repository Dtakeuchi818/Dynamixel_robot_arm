# 直接教示の自重補償

自重補償は**デフォルトOFF**です。従来の`teaching.yaml`によるトルクOFF教示はそのまま使えます。追加引数を指定しなければ、補償モデルの読み込みも電流モードへの切替も行いません。

補償を使う場合は、校正済みのアーム設定・URDF・補償設定を用意します。起動後はROSサービスでON/OFFできます。補償は姿勢固定ではなく、重力を打ち消す電流を加える制御です。手で動かせますが、摩擦・モデル誤差・電流上限により姿勢が徐々に変わる場合があります。

## 1. 実機のモデルを準備する

リポジトリの`arm.urdf.xacro`は質量・重心・一部の軸等が仮値です。これをそのまま実機の補償に使わず、CADまたは実測で確認してください。

各リンクに、リンク座標系での重心位置[m]と質量[kg]を書きます。

```xml
<inertial>
  <origin xyz="0.005 -0.002 0.065" rpy="0 0 0"/>
  <mass value="0.800"/>
  <!-- シミュレーション等で使う慣性テンソルもCAD値に合わせる -->
  <inertia ixx="0.001" ixy="0" ixz="0" iyy="0.001" iyz="0" izz="0.001"/>
</inertial>
```

数値は例です。上の慣性テンソルは仮値で、自重補償の計算には使いません。

- 関節の`origin`、`axis`、ゼロ姿勢をアーム設定の角度定義と一致させます。
- 重心の座標はCAD全体の原点ではなく、各URDFリンクの原点を基準にします。
- モータ、ブラケット、ねじ等は一体で動くリンクに含め、重量を二重計上しません。
- グリッパや把持物の重量も含めます。質量のない`tool0`等を除き、`inertial`の記載漏れに注意してください。未記載リンクは質量ゼロとして扱います。
- STLの`scale`は重心値に適用されません。mm→m、g→kgは別途変換します。
- 現在の`simple_link`マクロの重心は`0 0 length/2`です。実測値に合わせてマクロの引数へ重心座標を追加するか、リンクごとに記述します。

校正したxacroを、展開済みURDFとして保存します。以下の入力ファイル名は自分のファイルに置き換えます。

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
xacro /absolute/path/to/calibrated_arm.urdf.xacro use_ros2_control:=false \
  > runtime_configs/calibrated_arm.urdf
```

対応するモデルは、固定関節・回転関節（`revolute`/`continuous`）からなる単一ツリーです。直動関節、mimic関節は未対応です。可動関節名はアーム設定の全関節名（グリッパを含む）と一致させます。可視化用の形状は計算に使いません。

## 2. アーム設定と補償設定を作る

```bash
cp runtime_configs/teaching_gravity.example.yaml runtime_configs/teaching_gravity.yaml
cp runtime_configs/gravity_compensation.example.yaml runtime_configs/gravity_compensation.yaml
```

`teaching_gravity.yaml`のID、ポート、型番、向き、原点、外部減速比、可動域を校正します。`expected_model_number`も実機に合わせて設定してください。補償を使うには以下が必要です。

```yaml
arm:
  # name、role等は元の設定を維持
  read_only: false
  torque_on_activate: false
  bus_watchdog_ms: 200
```

`read_only=true`での通電禁止は維持しています。通常の読取専用教示設定に、フラグを足すだけで通電することはありません。

`gravity_compensation.yaml`を編集します。

```yaml
# 以下の係数は例。校正が終わるまではfalseのままにする。
model_calibrated: false
urdf_file: calibrated_arm.urdf
gravity_base: [0.0, 0.0, -9.81]
joints:
  joint_2:
    torque_constant_nm_per_a: 1.0
    compensation_ratio: 0.2
    max_current_a: 0.1
    current_ramp_a_per_s: 0.2
    damping_nm_s: 0.05
```

| 項目 | 意味 |
| --- | --- |
| `model_calibrated` | 質量・重心・軸・原点と電流換算を確認後に`true`にする。`false`では起動拒否 |
| `urdf_file` | 展開済みURDF。絶対パス、またはこのYAMLからの相対パス |
| `gravity_base` | URDFルート座標系での重力加速度[m/s²]。傾けて取り付けた場合は変更 |
| `joints` | 通電して補償する軸のみを列挙。`gripper_joint`自体の補償は対象外 |
| `torque_constant_nm_per_a` | Dynamixelの出力軸でのトルク定数[Nm/A]。実機で確認する。内蔵減速比を重ねて掛けない |
| `compensation_ratio` | 重力補償率、0〜1。省略時0.2 |
| `max_current_a` | 軸別電流上限[A]。実機Current Limit以下が必須 |
| `current_ramp_a_per_s` | 電流変化の上限[A/s]。ON直後はゼロから増加 |
| `damping_nm_s` | 速度と逆方向の抵抗[Nm·s/rad]。省略時0 |

外部減速比はアーム設定の`gear_ratio`、電流の方向は`direction`を使います。既存の`effort_per_ampere`の仮値を補償計算には使いません。無負荷電流やストール値だけから定数を確定せず、低電流で補償方向と実トルクを確認してください。

`compensation_ratio: 0`でも`damping_nm_s`が正なら減衰電流が出ます。完全に通電を止めるにはOFFサービスを使います。

## 3. ビルドと起動

依存関係にNumPyと`std_srvs`を追加しています。ROS環境と依存関係を準備した後、変更したパッケージをビルドします。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select \
  dynamixel_arm_core dynamixel_arm_driver dynamixel_arm_bringup
source install/setup.bash
```

補償を準備して**OFFで起動**します。`model_calibrated: true`にした有効な補償設定が必要です。

```bash
ros2 launch dynamixel_arm_bringup teach.launch.py \
  config_file:="$PWD/runtime_configs/teaching_gravity.yaml" \
  gravity_config_file:="$PWD/runtime_configs/gravity_compensation.yaml"
```

`manual`教示では全軸Torque OFFです。補償設定を読み込んでいても、ONにするまで電流制御モードへ切り替えません。

起動時からONにする場合だけ、引数を追加します。

```bash
ros2 launch dynamixel_arm_bringup teach.launch.py \
  config_file:="$PWD/runtime_configs/teaching_gravity.yaml" \
  gravity_config_file:="$PWD/runtime_configs/gravity_compensation.yaml" \
  gravity_compensation:=true
```

## 4. 起動後にON/OFFする

名前空間が既定の`leader`の場合：

```bash
# ON
ros2 service call /leader/gravity_compensation/enable std_srvs/srv/SetBool '{data: true}'

# OFF（全軸Torque OFF）
ros2 service call /leader/gravity_compensation/enable std_srvs/srv/SetBool '{data: false}'
```

`namespace`を変えた場合はサービス名の`leader`も置き換えます。設定なしで起動したノードではONを拒否します。`gravity_compensation`は起動時の指定であり、実行中の`ros2 param set`による変更は拒否します。現在状態は`/leader/diagnostics`の`gravity_compensation`、`gravity_faulted`で確認できます。

OFFは電流の漸減を待たず、全軸トルクを切って補償対象の元のOperating Modeを復元します。**OFF・終了・異常停止では支える力がなくなるため、先にアームを手や治具で支えてください。** 通常のOFF後はサービスで再びONにできます。

`gripper_mode:=keyboard`との併用には、アーム設定に従来の`gripper`校正も必要です。補償ON中はグリッパだけ位置制御を続けます。OFF操作ではグリッパもTorque OFFにし、以前の開閉目標を破棄します。補償を再ONするか、従来のkeyboard教示としてノードを再起動してください。

## 動作と異常時の扱い

毎周期、角度から順運動学で重心と回転軸をルート座標系へ変換し、下流リンクの`関節軸・((重心−関節位置)×重力)`を合計します。逆符号の補償トルクに補償率を掛け、速度に比例した減衰を加え、電流へ変換します。選択軸にだけ符号付きGoal Currentを同期送信し、位置目標による姿勢固定は行いません。

- 起動・ON時はTorque OFF → Watchdog解除 → 電流モード(0) → 目標電流ゼロ → 状態確認 → Watchdog設定 → 選択軸Torque ONの順です。
- 電流の絶対値と変化量を制限し、EEPROMのCurrent Limitは変更しません。
- 対応機種はXM430/XM540/XH540系で、電流単位は2.69 mAです。型番・モデル番号・機能は実機で確認してください。[ROBOTISのControl Table](https://emanual.robotis.com/docs/en/dxl/x/xh540-w270/)を参照してください。
- 標準周期は50 Hz。補償設定使用時は20 Hz以上、Watchdogは20〜200 msが必要です。
- 制御周期が200 msを超えた場合、通信異常、非有限値、可動域外、Hardware Error、温度70℃以上を検出した場合は補償を停止します。温度は既存処理と同じ約1秒周期で更新され、機器側の保護機能も必要です。
- 異常は保持し、自動再開しません。異常後は定期的なバス読出しも止めます。停止指令が届かない場合に、読出し通信でWatchdogを延命させないためです。原因を解消してノードを再起動してください。
- 補償設定使用時は`torque_off_on_shutdown=false`でも終了時にトルクを切り、元モードの復元を試みます。
- 電源断や強制終了では元モードを復元できない場合があります。通常の位置制御・keyboard教示の起動時に電流モード等が残っていれば、通電せず起動を拒否します。Torque OFFでOperating Modeを確認し、位置制御(3)等へ戻してから起動してください。

この制御は重さを軽減するもので、完全な静止保持や電源断時の落下防止を保証しません。初回はアームを支持し、小電流・低補償率で1軸ずつ方向と支える力を確認します。把持物を変更した場合もモデルの見直しが必要です。

## 検証

ROS環境・workspaceを読み込んだ状態で、次を実行します。

```bash
python3 -m pytest src/dynamixel_arm_core/test src/dynamixel_arm_driver/test -q
```

自動テストでは重力の符号、固定先端の重量、取付姿勢、分岐リンク、電流制限、モード復元、ON/OFF、異常停止を検証します。FakeTransportは電流で動く物理挙動やWatchdogの実時間動作を模擬しません。実機の補償精度・応答・停止は別途確認が必要です。
