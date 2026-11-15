# グリッパ付きの直接教示と再生

6軸のアームを手で動かしながら、グリッパをキーボードで開閉するか、手で動かして教示できます。既存の6関節JSON（version 1）は引き続き使用できます。

## ビルドと設定

```bash
cd /home/dtakeuchi/Matsushita-Lab_projects/Dynamixel_robot_arm
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`runtime_configs/teaching_gripper.example.yaml`をコピーし、ポート、ID、原点、向き、可動域を実機に合わせます。この例の開閉位置と電流値は校正値ではありません。`gripper`を実測で設定してください。通常運転用と教示用は別ファイルにし、開閉角と電流値は同じ値を使用します。

```bash
cp runtime_configs/teaching_gripper.example.yaml runtime_configs/teaching_gripper.yaml
cp runtime_configs/teaching_gripper.example.yaml runtime_configs/follower_gripper.yaml
```

通常の`runtime_configs/follower.yaml`には`gripper_joint`はありますが、`gripper:`節はありません。グリッパを駆動する設定には、次のように`gripper_joint`の安全制限と`gripper:`の校正値の両方が必要です。

```yaml
arm:
  # 他の必須項目は既存設定を維持
  read_only: false
  torque_on_activate: false
  bus_watchdog_ms: 200

joints:
  # 他の6関節は省略。角度範囲だけdegで、速度とstepはrad単位。
  - {name: gripper_joint, id: 7, model: XM430, expected_model_number: null,
     direction: 1, zero_position_raw: 2048, gear_ratio: 1.0,
     lower_limit_deg: -30.0, upper_limit_deg: 50.0,
     velocity_limit: 1.0, max_command_step: 0.03, effort_per_ampere: 1.0}

gripper:
  open_rad: -0.4
  closed_rad: 0.7
  goal_current_raw: 40
```

各項目の意味は次のとおりです。

| 設定 | 単位 | 内容 |
|---|---:|---|
| `gripper.open_rad` | rad | 開指令で移動する絶対関節角 |
| `gripper.closed_rad` | rad | 閉指令で移動する絶対関節角 |
| `gripper.goal_current_raw` | Dynamixelの生値 | 開閉・保持中に許可する電流。主に把持力の調整に使用 |
| `gripper_joint.lower_limit_deg` / `upper_limit_deg` | deg | ソフトウェアが許可するグリッパ全体の安全可動域 |
| `gripper_joint.velocity_limit` | rad/s | 最大角速度 |
| `gripper_joint.max_command_step` | rad/通信更新 | 急激な位置指令を防ぐ1回あたりの最大変化量 |

`open_rad`と`closed_rad`は異なる可動域内の角度です。大小関係はどちらでも対応します。例の`-0.4 rad`は約`-22.9 deg`、`0.7 rad`は約`40.1 deg`です。開閉速度は`gripper_joint.velocity_limit`と`max_command_step`の両方で制限します。

### 開閉角度の校正

先に`zero_position_raw`、`direction`、`gear_ratio`を校正してください。これらを後から変更すると、同じ実機姿勢に対応する`open_rad`と`closed_rad`も変わります。同じシリアルポートを使うlaunch、`check_motor`、バス走査をすべて停止し、アームを支持してから測定します。

XM430/XM540では、Torque OFFのグリッパを手で希望する開位置に置き、次の読取り専用コマンドを実行します。

```bash
ros2 run dynamixel_arm_tools check_motor \
  --config "$PWD/runtime_configs/follower_gripper.yaml" \
  --joint gripper_joint
```

`--delta`と`--execute`を付けない限り、Torque、位置、EEPROMには書き込みません。出力された`position_rad`を記録し、希望する閉位置でも同じ操作を行います。`check_motor`の機種確認はXM430-W350/W210、XM540-W150/W270用です。それ以外の対応機種では、次のTorque OFFの手動教示起動で`joint_states`を読みます。

```yaml
arm:
  read_only: true
  torque_on_activate: false
```

```bash
ros2 launch dynamixel_arm_bringup teach.launch.py \
  config_file:="$PWD/runtime_configs/teaching_gripper.yaml" \
  namespace:=follower gripper_mode:=manual

# 別端末。name配列でgripper_jointと同じ添字のpositionを確認する。
ros2 topic echo /follower/joint_states sensor_msgs/msg/JointState
```

機械的なストッパーへ押し付け続けないよう、実測した端から少し内側を目標にします。例えば実測端が開`-0.45 rad`、閉`0.75 rad`なら、余裕を持たせた設定例は次のようになります。余裕量は実機の組付け誤差、指先形状、必要ストロークから決めます。

```yaml
gripper:
  open_rad: -0.40
  closed_rad: 0.70
```

両方の値が`gripper_joint.lower_limit_deg`～`upper_limit_deg`内にあることを確認します。設定ファイルの構造、値の有限性、角度範囲は、実機へ接続せず次のコマンドで検査できます。この検査だけでは実機との対応や干渉の有無は確認できません。

```bash
ros2 run dynamixel_arm_tools inspect_config \
  "$PWD/runtime_configs/follower_gripper.yaml"
```

### 把持力とTorqueの設定

この実装ではNm単位のトルクを直接指定せず、`goal_current_raw`で電流を制限します。物体に接触して閉位置へ到達できない場合も、モータはこの電流制限の範囲で閉方向へ保持します。実際の指先力はリンク長、指先形状、摩擦、電源電圧などに依存するため、`goal_current_raw`をそのまま把持力[N]へ換算できません。

駆動時は全軸Torque OFFの後、グリッパを電流ベース位置制御（Operating Mode 5）に設定し、Goal Currentを書き込み・読戻し検証します。対応範囲はXM430/XM540/XH540系です。モード変更は実機に残り、機種によってゲイン等もリセットされるため、既存の調整値がある場合は確認してください。同じモードなら再書込みしません。EEPROMのCurrent Limitは変更せず、設定電流が実機上限を超えると起動を拒否します。

`goal_current_raw`は`1..2047`の整数で指定しますが、実際には実機EEPROMのCurrent Limit以下でなければ起動できません。XM430では1単位=2.69mAで、40は約108mAです。この値は例であり校正値ではありません。小さい値から開始し、軽い開閉、対象物の保持、長時間保持時の温度の順に確認しながら少しずつ上げてください。対応レジスタとモードの意味は[ROBOTIS公式マニュアル](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/)を参照してください。

`goal_current_raw`とTorque ON/OFFは別の設定です。用途ごとの`arm`設定は次のとおりです。

| 用途 | `read_only` | `torque_on_activate` | 起動後のTorque |
|---|---:|---:|---|
| 通常運転・軌道再生 | `false` | `true` | 全軸ON |
| キーボードグリッパ教示 | `false` | `false` | 6軸OFF、グリッパだけON |
| グリッパを含む完全手動教示 | `true` | `false` | 全軸OFF |

YAML変更後は、同じシリアルバスを使用するノードを停止してから再起動します。稼働中に設定ファイルを書き換えても、起動済みノードの校正角やGoal Currentは更新されません。

## キーボード教示（推奨）

教示と通常のfollower起動は同時に行いません。同じシリアルバスを所有するノードを停止してから切り替えます。

```bash
ros2 launch dynamixel_arm_bringup teach.launch.py \
  config_file:=/absolute/path/teaching_gripper.yaml \
  namespace:=follower gripper_mode:=keyboard
```

6関節のトルクはOFF、グリッパだけONになります。ON前に現在位置を目標へコピーします。別端末で次を起動します。

```bash
ros2 run dynamixel_arm_tools gripper_keyboard --namespace /follower
```

Enterキーで押下時点の実測状態を反転します（閉→開、開→閉）。`o`で開、`c`で閉、`q`で端末を終了します。実測状態は校正範囲の0.6以上を閉、0.4以下を開とし、中間域は前回状態（初回は開）を保持します。状態の受信前はEnterによる指令を送りません。入力は二値の目標変更で、押し続ける必要はありません。端末終了後も最後の開閉目標を保持します。教示ノード終了時は全軸トルクOFFです。最初にEnter、`o`または`c`を入力するまで、グリッパの移動指令と`teaching_states`の配信は開始しません。

初回確認では`gripper_joint.velocity_limit`と`max_command_step`を運用値より小さくし、指を挟まない状態で`o`と`c`を1回ずつ入力します。開閉方向、停止角、異音、引っ掛かりを確認してから速度と電流を段階的に上げます。

記録は次のように行います。

```bash
ros2 run dynamixel_arm_tools teach_repeat record /absolute/path/pick_place.json \
  --topic /follower/teaching_states --gripper --gripper-mode keyboard \
  --source-config /absolute/path/teaching_gripper.yaml
```

「開く→物体へ近づける→閉じる→移動する→開く」を教示し、Ctrl-Cで保存します。通常の`joint_states`は実関節だけを配信します。`teaching_states`には実関節と仮想項目`gripper_target`（0=開、1=閉）が同じメッセージ・時刻で含まれます。`--gripper`の記録には後者を使います。

## 手でグリッパを動かす場合

校正を含む設定を`read_only: true`、`torque_on_activate: false`にし、`gripper_mode:=manual`で起動します。全軸トルクOFFです。記録は同じですが`--gripper-mode manual`にします。

実測角を0=開、1=閉へ正規化し、0.6以上で閉、0.4以下で開、それ以外は前の目標を保持します。最初の中間域は開として扱います。接触によって十分閉じられない場合、手動方式では閉じる意図を角度だけから判別できません。物体を保持して運ぶデータにはキーボード方式を使ってください。

## 保存形式とAPI

version 2は従来の6関節`positions`に加えて各点に次を保存します。

```json
{
  "time": 1.2,
  "positions": [0, 0, 0, 0, 0, 0],
  "gripper_position": 0.2,
  "gripper_target": 1
}
```

`gripper_position`は実測角[rad]、`gripper_target`は二値の操作意図です。閉じる途中や物体に接触して停止した状態でも、目標は1のままです。metadataには設定のハッシュ、開閉校正、操作モードを保存します。リーダーの6軸mappingとグリッパの別機体への座標変換は別途校正が必要です。

`Trajectory`の`gripper_positions`と`gripper_targets`を同時に指定するとversion 2になります。既存`TrajectoryClient.execute()`で実行できます。開閉だけなら次のAPIを使用します。

```python
from dynamixel_arm_api.trajectory_client import TrajectoryClient

with TrajectoryClient('/follower') as arm:
    arm.wait_until_ready()
    arm.set_gripper(closed=True)  # アームは現在位置を保持
```

ROS actionでは`joint_1`～`joint_6`の後ろに`gripper_target`を付けた7要素のpositionsを受け付けます。最後の要素はradではなく0/1です。サーバがアームの6関節軌道と、校正角へ変換したグリッパ指令に分離します。JTC自身の契約は6関節のままです。グリッパは軌道と共通の経過時刻で直前の目標を保持し、補間しません。

## 検査・再生

教示を終了し、再生用設定を`read_only: false`、`torque_on_activate: true`へ切り替えます。同じ`gripper`校正と電流設定を含めて通常の`follower.launch.py`を起動します。

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  config_file:=/absolute/path/follower_gripper.yaml

ros2 run dynamixel_arm_tools teach_repeat validate /absolute/path/pick_place.json \
  --config /absolute/path/follower_gripper.yaml --speed 0.2
ros2 run dynamixel_arm_tools teach_repeat preview /absolute/path/pick_place.json \
  --config /absolute/path/follower_gripper.yaml --speed 0.2
ros2 run dynamixel_arm_tools teach_repeat prepare /absolute/path/pick_place.json \
  --config /absolute/path/follower_gripper.yaml --seconds 5
ros2 run dynamixel_arm_tools teach_repeat repeat /absolute/path/pick_place.json \
  --config /absolute/path/follower_gripper.yaml --speed 0.2
```

`prepare`は6軸だけを初期姿勢へ移動し、グリッパの目標を変えません。CLIプレビューは保存された実測グリッパ角を表示します。再生時の経路プレビューはアーム6軸です。

アームの位置到達、観測鮮度、診断、制御権は従来どおり検査します。グリッパは物体への接触で閉じ切らないため、閉位置への到達を成功条件にしません。末尾には開閉の全ストローク分の指令時間を確保しますが、物体を掴めたか・離せたかの判定は行いません。正常終了/HOLDでは最後のグリッパ目標を保持し、FAULTでは実測位置へ目標を切り替えます。教示終了時のTorque OFFでは把持は保持されません。

実機での把持試験と学習済みモデルの性能評価は別途必要です。画像付き収録・学習は[LeRobot側の手順](../../LeRobot_VLA/docs/gripper_learning.md)を参照してください。

自重補償付きの直接教示も利用できます。デフォルトはOFFです。専用の書込み可能設定を用い、手動教示・keyboard教示のどちらでも起動時引数またはサービスで切り替えます。[自重補償ガイド](gravity_compensation.md)を参照してください。

通常followerの動作指令より優先する`f`（アーム解放）・`h`（現在姿勢保持）、追加モード・サービスの仕様は[手動姿勢調整](manual_pose_adjustment.md)を参照してください。

通常followerでも`gripper_keyboard`のEnter / `o` / `c`を利用できます。グリッパ校正と起動時Torque ONが必要です。待機・軌道実行・アーム手動調整中に操作でき、軌道の開閉指令と競合する場合は後から受理した指令が優先されます。詳細は[手動姿勢調整と通常followerのグリッパ操作](manual_pose_adjustment.md)を参照してください。
