# followerの手動姿勢調整

通常のfollowerを起動したまま、待機中にアーム6軸のトルクをOFFにし、手で姿勢を変更してから現在姿勢で保持できます。起動時は従来どおりHOLD・現在姿勢でTorque ONです。無指令による自動OFFは行いません。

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
| `f` | HOLDかつ制御権未取得ならアーム6軸を解放しMANUAL_FREEへ移行 |
| `h` | 現在角を目標へ設定してTorque ON、HOLDへ移行 |
| Enter / `o` / `c` | 従来の教示用グリッパ開閉要求（通常followerの開閉にはTrajectoryClientを使用） |
| `q` / Ctrl-C | 操作端末を終了。実機のトルク状態は変更しない |

アームを支えた状態で`f`を押し、成功応答を確認してから姿勢を変更します。OFFでは自重でアームが下がります。希望の姿勢で静止させ、`h`を押して成功応答を確認してから手を離してください。グリッパの通電と最後の目標は維持します。`q`で終了してもOFF状態はOFFのままです。follower自体の終了は従来の終了時Torque OFF設定に従います。

## 状態と指令の扱い

HOLD → TORQUE_SWITCHING → MANUAL_FREE → TORQUE_SWITCHING → HOLDと遷移します。すでに要求した状態なら成功応答のみ返し、再切替しません。動作中・制御権取得中の`f`は拒否します。先に動作を停止し、制御権を解放してください。「指令なし」はトピックの受信間隔ではなく、HOLDかつ制御権未取得で判断します。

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
