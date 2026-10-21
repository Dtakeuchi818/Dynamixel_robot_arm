# グリッパ付きの直接教示と再生

6軸のアームを手で動かしながら、グリッパをキーボードで開閉するか、手で動かして教示できます。既存の6関節JSON（version 1）は引き続き使用できます。

## ビルドと設定

```bash
cd /home/dtakeuchi/Matsushita-Lab_projects/Dynamixel_robot_arm
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`runtime_configs/teaching_gripper.example.yaml`をコピーし、ポート、ID、原点、向き、可動域を実機に合わせます。この例の開閉位置と電流値は校正値ではありません。`gripper`を実測で設定してください。

```yaml
arm:
  # 他の必須項目は既存設定を維持
  read_only: false
  torque_on_activate: false
  bus_watchdog_ms: 200

gripper:
  open_rad: -0.4
  closed_rad: 0.7
  goal_current_raw: 40
```

`open_rad`と`closed_rad`は異なる可動域内の角度です。大小関係はどちらでも対応します。開閉速度は既存の`gripper_joint.velocity_limit`と`max_command_step`で制限します。

駆動時は全軸Torque OFFの後、グリッパを電流ベース位置制御（Operating Mode 5）に設定し、Goal Currentを書き込み・読戻し検証します。対応範囲はXM430/XM540/XH540系です。モード変更は実機に残り、機種によってゲイン等もリセットされるため、既存の調整値がある場合は確認してください。同じモードなら再書込みしません。EEPROMのCurrent Limitは変更せず、設定電流が実機上限を超えると起動を拒否します。

`goal_current_raw`は把持力[N]ではありません。XM430では1単位=2.69mAで、40は約108mAです。小さい値から実物に合わせて調整してください。対応レジスタとモードの意味は[ROBOTIS公式マニュアル](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/)を参照してください。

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

`o`で開、`c`で閉、`q`で端末を終了します。入力は二値の目標変更で、押し続ける必要はありません。端末終了後も最後の開閉目標を保持します。教示ノード終了時は全軸トルクOFFです。最初に`o`または`c`を明示入力するまで、グリッパの移動指令と`teaching_states`の配信は開始しません。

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
