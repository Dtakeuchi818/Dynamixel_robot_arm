# 検証とシミュレータ

## 実行

READMEのビルド後、次を起動する。ポートは開かず、速度制限付きの関節モデルを使う。

```bash
ros2 launch dynamixel_arm_bringup follower.launch.py use_simulator:=true use_rviz:=false
```

別端末でREADMEのvalidate、prepare、repeatを実施する。表示が必要ならuse_rvizを省略する。初期姿勢は`config/simulator.yaml`で指定し、設定可動域内に制限される。

FakeTransportは通信単体テスト用で、Goal PositionからPresent Positionが自動追従するモデルではない。軌道結合検証には`use_simulator:=true`を使う。

## 自動テスト

ROS本体とビルドしたworkspaceを読み込む。PYTHONPATHを独自設定する場合は既存値を消さず、ROSのrclpyを参照可能にする。

```bash
python3 -m pytest src/dynamixel_arm_core/test src/dynamixel_arm_driver/test src/dynamixel_arm_tools/test src/dynamixel_arm_control/test -q
```

ROS結合テストは起動済みシミュレータに対して実行する。専用のテスト環境でのみ実行すること。

```bash
python3 scripts/test_trajectory_sim.py
```

## 合格条件

- 正常な6関節軌道が完了し、実測終点が0.03 rad以内。
- 不正な時刻・関節数・NaN・可動域・速度・加速度超過を拒否する。
- 開始姿勢の大きな不一致を検出し、目標まで急動作させない。
- 同時実行を拒否し、通常キャンセルはHOLD、異常中断はFAULTとなる。
- 観測途絶・診断異常・制御権喪失を成功扱いしない。
- recordで保存したJSONをvalidate→prepare→repeatできる。

## 実機へ持ち越す確認

シミュレータは重力・慣性・摩擦・バックラッシュ・外乱・通信ジッタを評価できない。各関節の実測追従誤差、電源負荷、Watchdog、USB断、停止時の挙動、最大可搬条件を実機で測定する。RViz GUIの視覚的な品質も表示環境で確認する。

## 今回の検証結果（2026-10-19）

- ROS 2 Jazzy環境で、独立したbuild/install領域への9パッケージのビルド成功。
- core、driver、tools、controlのpytest：47件成功。
- シミュレータ結合試験：正常実行と実測終点、速度違反の拒否、記録JSONの再生、同時実行拒否、キャンセルとHOLD、始点不一致時の無移動とFAULT、実行中stopと復旧を確認。
- README記載のprepare、repeat、examples/lerobot_trajectory.pyを同じシミュレータで実行し成功。
- ROS actionを明示解放し、テスト用launchの各プロセスが正常終了することを確認。
- XML/YAML、ドキュメントの相対リンク、Python構文、diffの空白を検査。

実機の軌道追従、手動教示の操作性、RViz GUIの目視は未確認。実機での合格条件は上記手順に従って別途評価する。既存topic_based_ros2_control内の作業開始前からの変更は維持した。
