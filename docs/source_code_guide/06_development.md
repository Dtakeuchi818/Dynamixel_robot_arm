# 6. 変更箇所と検証の進め方

## 機能追加時の入口

- 軌道形式・補間・制約：core/trajectory.py。数学の極値検査とJTCの補間を一致させる。
- 実行・中断・監視：control/trajectory_server.py。許可heartbeatの開始・終了とfinallyの後処理を維持する。
- 教示形式・欠落検出：tools/teach_repeat.py。原本の上書きと黙った補正を避ける。
- LeRobot変換：外部プロジェクトでTrajectoryへ変換。基礎制御にLeRobot依存を持ち込まない。
- URDF更新：description/urdf。表示とdriverの関節座標を一致させる。
- グリッパ同期を追加する場合：外部契約、検査、controller、routerを同時に拡張する。現版は意図的に6関節のみ。

## 検証

1. ROS環境とworkspaceを読み込み、pytestを実行する。
2. クリーンビルドで削除済みMoveIt設定への参照がないことを確認する。
3. シミュレータ起動後、scripts/test_trajectory_sim.pyで実測到達・記録再生・不正入力・排他・停止を確認する。
4. RVizの予定／実測表示を確認する。
5. 実機で低速・小振幅から試験し、通信・負荷・落下・停止挙動を測定する。

古いbuild/installは削除済みのentry pointやlaunchを残す可能性がある。READMEの別ディレクトリへのクリーンビルドを使用する。既存submodule変更は本作業で巻き戻していない。
