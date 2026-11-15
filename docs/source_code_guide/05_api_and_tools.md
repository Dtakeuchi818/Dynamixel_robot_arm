# 5. 外部API・教示・再生ツール

## client.py / trajectory_client.py

`ArmClient`は独立ROSノード、内部MultiThreadedExecutor、Lockで保護した最新状態を持つ。observation(max_age_sec)は受信時刻の鮮度を確認してROS非依存の辞書型を返す。status、stop、recoverも同期API。制御権取得・heartbeatは実行サーバ内部で使用する。

`TrajectoryClient`はArmClientを継承し、execute_trajectoryのActionClientを追加する。executeはTrajectoryをJointTrajectoryへ変換し、受理と結果を待つ。タイムアウト・割込みではcancelを要求する。context manager終了でも進行中goalをcancelし、通信スレッドを終了する。実行窓口が制御権を持つので外部側でacquireしない。

`examples/lerobot_trajectory.py`のexecute_action_chunkは[N,6]を受け、実測を先頭に追加する具体例。停止型chunk実行であり、連続非同期ストリームではない。

## teach_repeat.py

- `record`：JointStateの時刻・要素・関節名・有限値を確認し、必要ならmappingを適用してversion付きJSONを排他的新規作成する。header相対時刻を使用する。状態途絶や時刻異常時は保存しない。
- `validate`：保存形式を読み込み、速度倍率を適用し、configと補間極値を検査する。ROSノードも実機接続も不要。
- `preview`：同じ検査後、表示専用trajectory_previewをTRANSIENT_LOCALで配信する。さらにpreview/joint_statesへ、経過時刻に対応する保存点の角度を補間せず配信する（点間は直前値を保持、1回再生後は終点保持）。グリッパ付きversion 2では保存された実測角を表示し、従来version 1では0固定。follower.launch.pyの専用robot_state_publisherとRVizの青い半透明PreviewRobotで表示する。Ctrl-Cまで継続する。
- `prepare`：現在実測と保存軌道の先頭点から2点軌道を作る。secondsで移動時間を指定し、共通actionで実行する。
- `repeat`：同じ検査後に共通actionで1回実行する。原本を書き換えない。

source_configのハッシュとsource_topicをmetadataに記録できる。mappingファイルはleader名、direction、scale、offsetを持ち、記録時点でフォロワー座標へ変換する。mappingの自動同定はしない。

## 維持した診断ツール

scan_busはバス走査、inspect_configは通信せずYAML検査、check_motorは単軸の状態読出し・計画確認・明示実行。scripts/check_hardware_micro_motion.pyとdiagnosticsの既存測定記録は実機校正の根拠として残す。使用例は[初期実機確認](../first_hardware_check.md)。

`gripper_keyboard`はEnter/o/cで二値目標を教示ドライバまたは通常followerへ送る。通常followerではHOLD/TRAJECTORY/MANUAL_FREEで操作でき、軌道とキーのグリッパ指令は最後に受理したものを優先する。`teach_repeat record --gripper`は`teaching_states`の実測角・目標を保存する。`TrajectoryClient.set_gripper(closed=True/False)`はアームを保持して開閉する。校正・起動条件は[グリッパ手順](../gripper_teaching.md)を参照。

通常followerの動作指令より優先する`f`（アーム解放）・`h`（現在姿勢保持）、追加モード・サービスの仕様は[手動姿勢調整](../manual_pose_adjustment.md)を参照してください。
