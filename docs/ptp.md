# 関節角度PTP

`ptp`は、開始時の実測姿勢を基準として、YAMLで指定した関節角度の目標点を順番に実行します。
MoveIt、Servo、キーボードは使用しません。既存のArmClientでLEROBOT制御権を取得し、
CommandRouterとMotorIoNode（シミュレータ時はJointCommandSimulator）へ指令します。
制御モード名はAPI共通のLEROBOTですが、学習モデルは不要です。

## 起動と計画確認

まず実機を使わないシミュレータで確認します。

```bash
source install/setup.bash
ros2 launch dynamixel_arm_bringup follower.launch.py \
  use_simulator:=true config_file:=runtime_configs/follower.yaml initial_mode:=HOLD \
  simulator_config_file:="$(ros2 pkg prefix --share dynamixel_arm_tools)/config/ptp_simulator.yaml"
```

別ターミナルで計画を確認します。既定は観測と計画・JSON保存のみで、制御権取得や指令送信は行いません。

```bash
source install/setup.bash
ros2 run dynamixel_arm_tools ptp \
  --config runtime_configs/follower.yaml \
  --points "$(ros2 pkg prefix --share dynamixel_arm_tools)/config/ptp_joint2.yaml"
```

同じコマンドに`--execute`を付けると実行します。
実機の場合は`use_simulator:=true`を外したfollowerを使用します。
follower起動自体が現在姿勢の保持とTorque ONを伴うため、PTPの計画確認とは別の操作です。
シミュレータと実機を同じnamespace・ROSドメインで同時起動しないでください。

```bash
ros2 run dynamixel_arm_tools ptp \
  --config runtime_configs/follower.yaml \
  --points "$(ros2 pkg prefix --share dynamixel_arm_tools)/config/ptp_joint2.yaml" \
  --execute --output diagnostics/ptp_result.json
```

## 目標点

`offset_deg`は起動時の実測角度からの相対角度です。直前の点からの相対角度ではありません。
`positions_deg`は校正済みROS関節角度の絶対値です。各点ではどちらか一つを指定します。
未指定軸はグリッパを含めて開始時の角度を保持します。`offset_deg: {}`で開始姿勢へ戻れます。

```yaml
points:
  - name: plus
    offset_deg: {joint_2: 0.5}
  - name: start
    offset_deg: {}
  - name: absolute_example
    positions_deg: {joint_2: 30.0}
    duration_sec: 4.0
```

絶対角度の例は書式例です。実測姿勢からの移動量が既定上限0.01 radを超える場合は拒否されます。
目標点と監視値を実機の姿勢に合わせてレビューしてから使用してください。

## 補間・監視・停止

- 全点の関節名・可動域・開始姿勢からの最大変位を制御権取得前に検証します。
- 5次補間を最大50 Hzで送信し、ピーク速度を指定速度・YAMLの関節速度上限・指令step以下に制限します。
- 各点は位置誤差と実測速度が許容値以内で`settle_time_sec`継続してから次へ進みます。
- 状態受信途絶、制御権喪失、追従誤差、保持軸の変位、最大変位、到達タイムアウトで中断します。
- 成功時は制御権を解放してHOLDへ移行します。Ctrl+Cや異常時は可能なら新鮮な実測角度を保持指令として送り、FAULTへ移行します。
- PTP自身はトルクを切りません。FAULTは物理的な非常停止ではなく、ドライバの通信タイムアウト時保持も働きます。
- JSONには開始姿勢、計画、各周期の指令・実測・速度・effort、到達結果、中断理由を保存します。

`settings`の単位は角度rad、速度rad/s、時間秒です。設定一覧は同梱の`config/ptp_joint2.yaml`を参照してください。
`timeout_sec`は補間終了後の到達待ち上限です。実測値の受信鮮度はPCの単調時計で確認します。

このPTPは関節空間の直線補間であり、手先の直線軌道や衝突回避を保証しません。
実機の手先・リンクを地面や治具へ接触させず、支持が関節動作を拘束しない状態で使ってください。
現在発生している実機の追従・他軸変位の問題は、この実装で解消したとはしていません。
