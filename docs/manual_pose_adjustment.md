# followerの手動姿勢調整

通常のfollowerを起動したまま、動作中でもアーム6軸のトルクをOFFにし、手で姿勢を変更してから現在姿勢で保持できます。起動時は従来どおりHOLD・現在姿勢でTorque ONです。無指令による自動OFFは行いません。

## 起動とキー操作

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py config_file:="$PWD/runtime_configs/follower.yaml"
```

別の対話端末で既存の操作ノードを起動します。

```bash
ros2 run dynamixel_arm_tools gripper_keyboard --namespace /follower
```

| キー | 操作 |
|---|---|
| `f` | 動作指令より優先してアーム6軸を解放しMANUAL_FREEへ移行 |
| `h` | 現在角を目標へ設定してTorque ON、HOLDへ移行 |
| Enter / `o` / `c` | グリッパ開閉（Enter=実測開閉状態の反転、o=開、c=閉。通常followerでも使用可能） |
| `q` / Ctrl-C | 操作端末を終了。実機のトルク状態は変更しない |

アームを支えた状態で`f`を押し、成功応答を確認してから姿勢を変更します。OFFでは自重でアームが下がります。希望の姿勢で静止させ、`h`を押して成功応答を確認してから手を離してください。グリッパの通電と最後の目標は維持します。`q`で終了してもOFF状態はOFFのままです。follower自体の終了は従来の終了時Torque OFF設定に従います。

## 状態と指令の扱い

HOLD → TORQUE_SWITCHING → MANUAL_FREE → TORQUE_SWITCHING → HOLDと遷移します。すでに要求した状態なら成功応答のみ返し、再切替しません。`f`は動作中・制御権取得中でも受け付け、既存の制御権を取り消して指令転送を遮断し、アームをTorque OFFにします。TRAJECTORYからもTORQUE_SWITCHINGを経由してMANUAL_FREEへ移行できます。取り消した制御権の古いトークンによるモード変更・解放要求は拒否します。切替処理中の追加操作は拒否します。

手動調整中・切替中は新規の制御権取得を拒否し、位置指令を破棄します。保持復帰時は実機から現在角を再取得し、全対象軸の有限値と可動域を確認してGoal Positionへ書き込み、前回指令値も更新してから通電します。以前の軌道は自動再開しません。改めて新しい動作を要求してください。

現在角の取得・検証・切替に失敗した場合はアームのOFFを試み、FAULTへ移行します。原因を解消してrecoverするとMANUAL_FREEへ戻るため、`h`で明示的に保持へ戻してください。可動域外の角度を境界へ丸めて通電することはありません。通信故障時にはOFFの成功も保証できないため、応答の確認失敗表示を確認してください。

## サービスと対応範囲

- `/follower/manual_hold`：`std_srvs/srv/SetBool`。`false`=解放、`true`=現在姿勢保持。通常はこちらを使用します。
- `/follower/hardware/manual_hold`：同型の内部実機サービス。mode_managerが使用するため、直接操作しないでください。
- `control_mode` / `arm_status.mode`にMANUAL_FREEとTORQUE_SWITCHINGを追加。両状態のreadyはfalseです。

```bash
ros2 service call /follower/manual_hold std_srvs/srv/SetBool '{data: false}'
ros2 service call /follower/manual_hold std_srvs/srv/SetBool '{data: true}'
```

書込み可能な通常follower（teaching_mode=off）が対象です。教示モードの既存teaching/hold・自重補償は変更しません。簡易シミュレータは非対応で、実機サービスがない場合は要求を拒否します。FakeTransportでは処理経路を確認できますが、自重や実際の保持性能は再現しません。

## 通常followerでのグリッパ開閉

同じ`gripper_keyboard`から、`o`で開、`c`で閉、Enterで受信済みの実測開閉状態を反転した目標を送れます。グリッパ状態が未受信ならEnterは指令しません。`gripper`校正を含む設定（例：`runtime_configs/follower_gripper_fold_exp.yaml`）を使い、`read_only: false`、`torque_on_activate: true`で通常followerを起動してください。

HOLD・TRAJECTORY・MANUAL_FREEで受け付けます。`f`でアーム6軸を解放した後もグリッパは通電を続け、キーで開閉できます。アームの目標やトルク状態は変更せず、グリッパだけを設定済みの速度・1周期あたりの変化量で制限して動かします。FAULT・DISABLED・TORQUE_SWITCHINGでは新規キー指令を拒否し、FAULT・DISABLEDでは保留していた開閉目標も破棄します。

入力トピックは`/follower/gripper/closed`（`std_msgs/msg/Bool`、false=開、true=閉）です。軌道からのグリッパ指令と競合する場合、最後にドライバが受理した指令を優先します。キー目標は到達まで周期的に送信しますが、後から軌道のグリッパ指令が届いた時点でキー目標を解除します。アーム関節だけの指令では解除しません。軌道が開閉指令を連続送信している間は、キーによる変更も後続の軌道指令に上書きされます。手での姿勢調整と開閉を優先するには`f`で軌道を中断してください。
