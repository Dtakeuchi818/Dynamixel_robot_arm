# 実際のCADからRViz表示モデルを作成する

本リポジトリのSOLIDWORKS／STEPデータから表示用メッシュを作り、既存のURDFとRVizへ組み込む手順です。**リンク単位のSTLを書き出し、URDFのvisualを置き換える方法**を基本とします。SOLIDWORKSが使える場合と、STEPをFreeCADで扱う場合の両方を説明します。

この文書は作業手順であり、CADの変換・寸法測定・メッシュへの置換はまだ実施していません。ファイル名から分かる対応は候補として記載しています。実際の部品構成、座標、組立姿勢はCADを開いて確認してください。

## 1. 対象ファイルと作業の流れ

| 対象 | 場所 | 用途 |
|---|---|---|
| 元アセンブリ | `arm_CAD/solidworks/DYNAMIXEL_ROBOT_ARM.SLDASM` | 組立位置、回転軸、部品の所属確認 |
| 元部品 | `arm_CAD/solidworks/*.SLDPRT` | SOLIDWORKSでの部品編集・書出し |
| 中間形式 | `arm_CAD/STEP/Base.STEP`、`Link1.STEP`〜`Link6.STEP`、`Finger.STEP` | FreeCADなどでの変換 |
| モータ関係CAD | `arm_CAD/solidworks/`内のモータ・アイドラ部品 | モータ外形を含めたい場合に配置を確認 |
| 表示メッシュの配置先 | `src/dynamixel_arm_description/meshes/visual/` | 新規作成するSTLの保存先 |
| ロボット定義 | `src/dynamixel_arm_description/urdf/arm.urdf.xacro` | visual、関節位置・軸の設定 |
| インストール定義 | `src/dynamixel_arm_description/CMakeLists.txt` | 既に`meshes/`をインストール対象に含む |

```text
SOLIDWORKSアセンブリ / STEP
            ↓ リンクの所属・ゼロ姿勢・原点を確認
    リンクごとの表示用STL
            ↓ meshes/visualへ配置
     arm.urdf.xacroのvisualを置換
            ↓ ビルド・再起動
    RVizで寸法・姿勢・関節運動を確認
```

STEPやSLDASMをそのままURDFのmesh filenameへ指定する手順ではありません。RViz用の表示形状としてSTL等へ変換します。最初は色やテクスチャの管理が簡単な「STL＋URDFのmaterial」を推奨します。色・テクスチャを持つDAEを採用する場合は別途、使用するRViz環境で読込みと関連画像の配置を確認してください。

## 2. CAD部品をURDFのリンクへ割り当てる

現在の構造は次のとおりです。関節名は制御API・保存軌道との契約なので維持します。

```text
base_link → joint_1 → link_1 → joint_2 → link_2
          → joint_3 → link_3 → joint_4 → link_4
          → joint_5 → link_5 → joint_6 → link_6
          → tool0_fixed → tool0 → gripper_joint → gripper_link
```

| URDFリンク | CADファイルの候補 | 出力名の例 |
|---|---|---|
| `base_link` | `Base.STEP`とベースに固定された部品 | `base.stl` |
| `link_1`〜`link_6` | 対応する`Link1.STEP`〜`Link6.STEP`と、そのリンクに固定された部品 | `link_1.stl`〜`link_6.stl` |
| `tool0` | 現在は手先基準の固定フレーム | 原則メッシュ不要 |
| `gripper_link` | `Finger.STEP`など、gripper_jointで動く部品 | `gripper.stl` |

**URDFの1リンクは、一緒に動く剛体の単位です。** CADの1ファイルと常に1対1になるわけではありません。

- モータ本体、ブラケット、ねじ等は、固定されている側のリンクへ含めます。回転出力側に固定された部品とは分けます。
- 全アセンブリを1枚のSTLにすると、関節ごとの動きを表現できません。
- `Finger.STEP`がグリッパ全体を含むとは限りません。固定側と可動側、対向指の構造を確認します。
- 現在のグリッパは1自由度の簡易モデルです。対向指まで表現するために追加関節やmimicが必要なら、別途URDFを拡張します。6関節軌道へ新しい制御軸を勝手に追加しないでください。
- メッシュを増やすためだけに直列関節構造を変更せず、同じリンク内の複数visualで部品を表す方法も使えます。

## 3. 単位・原点・ゼロ姿勢を先に決める

### 3.1 単位

ROSの長さはm、角度はrad、質量はkgが基本です。右手系を使用します。根拠は[REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)です。

STL自体には単位情報がないため、書出し時の数値がmmかmかを記録します。

| STL内の座標値 | URDFのmesh scale |
|---|---|
| mmとして書き出した | `0.001 0.001 0.001` |
| mとして書き出した | `1 1 1` |

例えばCADで100 mmの辺が、RVizで0.1 mになれば正しい倍率です。CADでmへ変換したうえでscaleも0.001にすると、さらに1000分の1になります。**倍率の変換は一度だけ**行います。FreeCADの一般的なメッシュ出力はmmを前提に扱うため、既知寸法での確認が必要です。[FreeCAD公式資料](https://github.com/FreeCAD/FreeCAD-documentation/blob/main/wiki/Export_to_STL_or_OBJ.md)

なお、`visual/origin`や`joint/origin`のxyzは常にmです。mesh scaleは、originのxyzまでは変換しません。

### 3.2 リンク原点

作業を簡単にするには、各STLを**対応するURDFリンクの座標系で**出力します。

- `base_link`：ベースの設置基準。
- `link_i`：基本的には`joint_i`の回転中心を原点とする、現在のURDFの子リンク座標系。
- `tool0`：手先位置の基準。表示メッシュの端と一致させるだけでなく、軌跡表示でどの点を追うかに合わせます。

各リンクについて「CADの基準位置」「回転軸」「URDFでのxyz/rpy」「STLの単位」を記録しておくと再出力できます。

| リンク | CAD上の原点の目印 | 正回転軸 | STL単位 | visual xyz/rpy |
|---|---|---|---|---|
| `link_1` | 出力軸中心など、実測して記入 | 現URDFではZ | mmまたはm | 合わせて出力できれば全て0 |
| `link_2` | 同上 | 現URDFではY | 同上 | 同上 |
| `link_3` | 同上 | 現URDFではY | 同上 | 同上 |
| `link_4` | 同上 | 現URDFではZ | 同上 | 同上 |
| `link_5` | 同上 | 現URDFではY | 同上 | 同上 |
| `link_6` | 同上 | 現URDFではZ | 同上 | 同上 |

軸は現ソースの値であり、実機CADで正しいと確認済みという意味ではありません。

### 3.3 visual originとjoint originを分ける

| 設定 | 意味 | 変更の影響 |
|---|---|---|
| `visual/origin` | リンク座標から表示メッシュへの位置・向き | 外観の配置 |
| `joint/origin` | 親リンクから関節／子リンク基準への、関節角0での位置・向き | 下流全体のTFと運動学 |
| `joint/axis` | 関節座標で表した回転軸 | 正回転方向と関節運動 |
| `inertial/origin` | 重心位置・慣性の基準 | 物理パラメータ |

この区別は[ROS 2公式URDFチュートリアル](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/URDF/Building-a-Visual-Robot-Model-with-URDF-from-Scratch.rst)に説明があります。

アセンブリ全体の原点をそのまま各リンクのSTLへ残すと、URDFの関節配置と二重に移動して見えることがあります。一般には、組立全体のCAD座標をW、リンク座標をL、部品座標をCとすると、リンク内の部品配置は次で求めます。

```text
T_LC = inverse(T_WL) × T_WC
```

これは座標を列ベクトルで扱う場合の変換式です。CADの組立位置をリンクローカルへ変換してから出力するか、その変換をvisual originで表します。同じ補正をCAD側とURDF側の両方へ入れないでください。

### 3.4 ゼロ姿勢

CADの見やすい組立姿勢が、ROS関節角0の姿勢とは限りません。`zero_position_raw`、`direction`、`gear_ratio`で定義される実機関節座標と、CADの関節角0を一致させます。ずれを隠すためだけにモータの校正値を変更しないでください。

各関節のCADゼロ姿勢における親子フレームを決め、親から子への変換をjoint originへ、回転軸をaxisへ反映します。joint originのrpyはradです。正回転は右手則で確認します。[ROS 2公式：可動関節モデル](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/URDF/Building-a-Movable-Robot-Model-with-URDF.rst)

## 4. SOLIDWORKSから書き出す場合

元のアセンブリと部品ファイルがあるので、SOLIDWORKSを使用できるなら、組立状態を確認できるこの経路を推奨します。

1. `DYNAMIXEL_ROBOT_ARM.SLDASM`を開き、参照部品の欠落・抑制状態を確認します。
2. ROSの関節角0に対応する構成を作り、各回転中心と正方向を確認します。
3. 1リンクとして一緒に動く部品を選びます。必要なら、そのリンクの部品だけを含む書出し用の部品／サブアセンブリを用意します。
4. リンク座標系に対応する出力座標系を作成します。
5. 「名前を付けて保存」でSTLを選び、オプションを開きます。
6. 出力座標系、単位、バイナリ形式、分割精度を確認して保存します。
7. 保存したSTLを別途開き、リンク原点と既知寸法が意図どおりか確認します。

出力座標系や単位の指定は[SOLIDWORKS公式：STL書出しオプション](https://help.solidworks.com/2022/english/SolidWorks/sldworks/HIDD_STL.htm?id=cab4aa18b25e41b296d603eb82646212)、座標系作成の考え方は[公式：Coordinate Systems](https://help.solidworks.com/2026/english/SolidWorks/sldworks/c_Coordinate_Systems.htm?id=23.7.4)を参照してください。メニュー名やオプションの位置はバージョンにより異なります。

出力対象の選択方法によって、複数部品が個別ファイルになるか、1ファイルにまとまるかが変わります。「選択した部品だけを出したつもりで全アセンブリが含まれていないか」も確認します。

## 5. STEPをFreeCADで変換する場合

SOLIDWORKSを使用できない場合の経路です。メニュー名はFreeCADのバージョン・表示言語によって異なります。

1. FreeCADで`arm_CAD/STEP/Link1.STEP`を開きます。
2. ツリーと形状を確認し、複数ソリッドがある場合は出力対象を選びます。STEP単体には、元アセンブリの関節構造や配置がそろっていない可能性があります。
3. 測定機能で既知寸法と回転中心を確認します。
4. Placement等を使ってリンク基準へ位置・向きを合わせます。元STEPは保持し、作業用FreeCADファイルを別名で保存します。
5. Mesh／Mesh Designワークベンチへ切り替え、対象Shapeからメッシュを生成します。
6. 生成されたメッシュを選び、バイナリSTLで書き出します。ファイル名は`link_1.stl`等に揃えます。
7. ベースと残りのリンクについて繰り返します。

基本操作は[FreeCAD公式：Export to STL or OBJ](https://github.com/FreeCAD/FreeCAD-documentation/blob/main/wiki/Export_to_STL_or_OBJ.md)を参照してください。この資料は旧Wikiの公式アーカイブで、画面は古い版のものです。

メッシュ化の精度は、まず回転軸穴や外形を確認できる程度に設定し、RVizでの軽さと外観を見て調整します。ねじ山、細かい刻印、内部構造など表示に不要な形状を除くと軽量化できます。画面上の表示精度と、STL書出し時の分割精度を同じ設定と思い込まないようにします。

## 6. メッシュをパッケージへ配置する

リポジトリのルートで保存先を用意します。

```bash
mkdir -p src/dynamixel_arm_description/meshes/visual
```

作成後の配置例：

```text
src/dynamixel_arm_description/meshes/
├── README.md
└── visual/
    ├── base.stl
    ├── link_1.stl
    ├── link_2.stl
    ├── link_3.stl
    ├── link_4.stl
    ├── link_5.stl
    ├── link_6.stl
    └── gripper.stl
```

これらは作成するファイル名の例で、現時点では存在しません。ファイル名の大文字・小文字をURDFと一致させます。CAD元データと、出力時の単位・座標系・精度・所属部品の記録も残してください。

## 7. 既存Xacroのvisualを置き換える

### 7.1 link_1〜link_6

現在の`simple_link`マクロは、表示と衝突形状を円柱で生成しています。同マクロを次のように編集します。

1. paramsへ`mesh_file`を追加する。
2. visual内の円柱をmeshへ置き換える。
3. 表示メッシュをリンク座標へ合わせて出力した場合、visual originを0にする。
4. collisionとinertialは、まず既存の内容を維持する。

変更対象の抜粋は次のとおりです。**この抜粋でマクロ全体を上書きせず、既存のcollisionとinertialを残してください。** 例ではSTLの座標値をmmで出力したものとします。

```xml
<xacro:macro name="simple_link" params="name length radius mass mesh_file">
  <link name="${name}">
    <visual>
      <origin xyz="0 0 0" rpy="0 0 0"/>
      <geometry>
        <mesh filename="package://dynamixel_arm_description/meshes/visual/${mesh_file}"
              scale="0.001 0.001 0.001"/>
      </geometry>
      <material name="arm_gray">
        <color rgba="0.32 0.36 0.40 1"/>
      </material>
    </visual>
    <!-- この位置に既存のcollisionとinertialをそのまま残す -->
  </link>
</xacro:macro>
```

6箇所のマクロ呼出しも、mesh_fileを付けた次の形へ変更します。

```xml
<xacro:simple_link name="$(arg prefix)link_1" length="${link_1_length}" radius="0.045" mass="0.7" mesh_file="link_1.stl"/>
<xacro:simple_link name="$(arg prefix)link_2" length="${link_2_length}" radius="0.040" mass="0.8" mesh_file="link_2.stl"/>
<xacro:simple_link name="$(arg prefix)link_3" length="${link_3_length}" radius="0.038" mass="0.7" mesh_file="link_3.stl"/>
<xacro:simple_link name="$(arg prefix)link_4" length="${link_4_length}" radius="0.032" mass="0.4" mesh_file="link_4.stl"/>
<xacro:simple_link name="$(arg prefix)link_5" length="${link_5_length}" radius="0.030" mass="0.3" mesh_file="link_5.stl"/>
<xacro:simple_link name="$(arg prefix)link_6" length="${link_6_length}" radius="0.028" mass="0.25" mesh_file="link_6.stl"/>
```

`prefix`はTFリンク名の接頭辞です。STLのファイル名まで`leader_link_1.stl`等に変える必要はありません。

CADで原点を合わせられない場合は、visual originにそのずれを設定します。例えばリンク原点からメッシュ原点が+Zへ10 mmの場合はxyzを`0 0 0.010`とします。向きの補正もrpyへ入れます。符号はCADで測定した変換から求めます。

### 7.2 ベースとグリッパ

`base_link`、`gripper_link`はマクロ外にあるので、それぞれのvisual/geometryを同様のmesh指定へ変更します。

```xml
<visual>
  <origin xyz="0 0 0" rpy="0 0 0"/>
  <geometry>
    <mesh filename="package://dynamixel_arm_description/meshes/visual/base.stl"
          scale="0.001 0.001 0.001"/>
  </geometry>
</visual>
```

これはベース用の例です。グリッパ用はfilenameを`gripper.stl`へ読み替えます。いずれもリンク基準で出力した場合のoriginです。ベースの既存visualにある`base_height / 2`は円柱／箱の中心配置用であり、メッシュへ置き換えた後もそのまま残すとは限りません。

### 7.3 関節寸法・質量・衝突形状

メッシュを変えただけでは、関節間距離や回転軸は変わりません。現在の`link_*_length`やjoint originには仮値を含むため、CADで測定して必要な箇所を修正します。軸間に横方向のずれや固定角があれば、長さの数値だけではなくxyz/rpyへ反映します。

質量・重心・慣性もSTLから自動更新されません。CADの材料設定と質量特性を確認し、必要な場合にinertialへ反映します。単位はkg、m、kg·m²です。慣性は重心と座標軸の定義も合わせます。表示確認だけなら物理パラメータの完成を待つ必要はありませんが、現在の仮値を実測値として扱わないでください。

collisionは軽量な基本形状のままでも表示モデルとは独立に扱えます。本リポジトリはcollisionタグを記述していても、軌道の自己衝突・環境衝突検査を実行しません。[ROS 2公式：物理・衝突プロパティ](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/URDF/Adding-Physical-and-Collision-Properties-to-a-URDF-Model.rst)

## 8. ビルドと静的確認

新しい端末でROS本体を読み込み、[READMEの移行手順](../README.md)と同じ生成先へビルドします。以下は`build_trajectory`／`install_trajectory`を使用する例です。

```bash
source /opt/ros/jazzy/setup.bash
colcon --log-base log_trajectory build --build-base build_trajectory --install-base install_trajectory --symlink-install --packages-up-to dynamixel_arm_description
source install_trajectory/setup.bash
xacro src/dynamixel_arm_description/urdf/arm.urdf.xacro use_ros2_control:=false > /tmp/dynamixel_arm_cad.urdf
```

`check_urdf`が導入されていれば、展開したURDFのツリーを検査できます。

```bash
check_urdf /tmp/dynamixel_arm_cad.urdf
```

構文・ツリー検査だけではメッシュの寸法や関節軸の正しさは確認できません。パッケージ側へメッシュが配置されたことも確認します。

```bash
ros2 pkg prefix --share dynamixel_arm_description
ls install_trajectory/dynamixel_arm_description/share/dynamixel_arm_description/meshes/visual
```

通常の`build/`・`install/`を使う場合は、その生成先とsetupへ読み替えます。異なる生成先の古いsetupを重ねて読み込まないでください。既に起動中のrobot_state_publisherとRVizは、URDF変更後に再起動します。

## 9. 実機を動かさずRVizで確認する

### 9.1 ゼロ姿勢

実機ノードやシミュレータを起動せず、表示用の関節状態だけで確認できます。

```bash
ros2 launch dynamixel_arm_description display.launch.py use_joint_state_publisher:=true
```

- Fixed Frame：`base_link`
- RobotModelのDescription Topic：`/robot_description`（このdisplay.launch.pyでは再生launchの`/follower/robot_description`からリマップ）
- 実際のアセンブリと、寸法・配置・軸中心を比較する。
- RobotModelのリンク座標表示、またはTF表示を使い、リンク原点とCADの回転中心を比較する。
- この静的表示では軌道Markerのpublisherを起動しないため、Markerが出なくても異常ではない。

### 9.2 1関節ずつ動かす

ゼロ姿勢表示のlaunchを終了し、関節状態の自動publisherを使わずに再起動します。

```bash
ros2 launch dynamixel_arm_description display.launch.py use_joint_state_publisher:=false
```

別端末で、例えばjoint_2だけを+0.2 radにした表示用状態を配信します。

```bash
ros2 topic pub -r 20 /follower/joint_states sensor_msgs/msg/JointState "{header: auto, name: [joint_1, joint_2, joint_3, joint_4, joint_5, joint_6, gripper_joint], position: [0.0, 0.2, 0.0, 0.0, 0.0, 0.0, 0.0]}"
```

`header: auto`で配信のたびに現在時刻を設定します。headerを省略すると時刻がゼロになり、`robot_state_publisher`のTF更新が抑制されてRVizの姿勢が変わらない原因になります。

この手順は表示だけを起動した環境で実施してください。実機・シミュレータが同じjoint_statesを配信している状態で併用すると、モデルが交互に異なる姿勢へ切り替わります。この状態topicは実機への動作指令ではありません。

配列の対象関節だけを変え、正負の小さい角度で順番に確認します。回転軸の中心で回り、上流側は動かず、下流側だけが追従することを確認します。CADで部品がリンクに正しく所属しているかも、この段階で分かります。

### 9.3 teach&repeatとの統合

表示だけのlaunchと手動publisherを終了した後、READMEのシミュレータ起動と軌道プレビュー／再生を実行します。

`trajectory_visualizer.py`の予定姿勢と軌跡は、メッシュの頂点ではなくURDFのjoint origin／axisと`tool0`から計算されます。外観だけを修正したときは線の形が変わらない場合があります。手先の線とメッシュの実際の作業点を一致させるには、`tool0_fixed`の位置もCADに合わせてください。

## 10. よくある問題

| 症状 | 主な確認箇所 |
|---|---|
| 1000倍大きい／小さい | STLの座標単位とmesh scale。二重変換していないか |
| 部品が全て同じ場所へ重なる | 各リンクのローカル原点、joint origin、CAD出力座標系 |
| 部品が離れる／二重にずれる | 組立全体の座標を残したままjoint originも足していないか |
| ゼロ姿勢だけ合い、関節を回すとずれる | joint originとaxis。visual originで関節位置の誤りを隠していないか |
| モータやねじが別のリンクについて動く | 剛体への所属。固定側／出力側の部品をまとめ違えていないか |
| RobotModelにメッシュ読込みエラー | package名、ファイル名の大小文字、ビルド先、setup、インストール済みファイル |
| 見えない、TFエラーになる | Fixed Frame、Description Topic、JointStateとTFの配信 |
| 暗い、面の一部が消える | 法線方向、壊れた面、重複面、material、負の倍率による鏡映 |
| 表示が重い | ねじ・内部形状の省略、メッシュ分割精度、リンクごとの面数 |
| 変更が反映されない | 古いinstallを参照していないか、再ビルドとノード再起動 |
| CADモデルは合うが予定軌道の線がずれる | joint origin／axisとtool0。メッシュだけの補正では運動学は変わらない |

## 11. 完了時に確認すること

- 全リンクの既知寸法がm換算で一致する。
- CADのゼロ姿勢と、ROS関節角0での組立姿勢が一致する。
- 6関節それぞれの回転中心・正方向・親子関係が一致する。
- グリッパの固定側と可動側を取り違えていない。
- 表示用メッシュとURDFファイルが、ビルド後のパッケージから読める。
- シミュレータの現在姿勢・指令・予定軌道が同じURDF基準で表示される。
- CADの版、出力単位、座標系、メッシュ化設定、所属部品を記録している。

## 12. 参考資料

確認日：2026-10-19。リンク先のUIは利用するCADのバージョンに合わせて読み替えてください。

1. [ROS 2 Jazzy：Building a visual robot model](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/Building-a-Visual-Robot-Model-with-URDF-from-Scratch.html) — visual、mesh、origin、materialの基礎。[公式ソース](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/URDF/Building-a-Visual-Robot-Model-with-URDF-from-Scratch.rst)。
2. [ROS 2 Jazzy：Building a movable robot model](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/Building-a-Movable-Robot-Model-with-URDF.html) — 可動関節、axis、可動域。[公式ソース](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/URDF/Building-a-Movable-Robot-Model-with-URDF.rst)。
3. [ROS 2 Jazzy：Physical and collision properties](https://docs.ros.org/en/jazzy/Tutorials/Intermediate/URDF/Adding-Physical-and-Collision-Properties-to-a-URDF-Model.html) — visualとcollision、質量・慣性。[公式ソース](https://github.com/ros2/ros2_documentation/blob/jazzy/source/Tutorials/Intermediate/URDF/Adding-Physical-and-Collision-Properties-to-a-URDF-Model.rst)。
4. [REP-103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst) — ROSの単位系と座標系。
5. [FreeCAD公式：Export to STL or OBJ](https://github.com/FreeCAD/FreeCAD-documentation/blob/main/wiki/Export_to_STL_or_OBJ.md) — STLへの書出し、単位とメッシュ化。旧Wikiの公式アーカイブ。
6. [SOLIDWORKS公式：STL export options](https://help.solidworks.com/2022/english/SolidWorks/sldworks/HIDD_STL.htm?id=cab4aa18b25e41b296d603eb82646212) — 出力単位、精度、出力座標系。
7. [SOLIDWORKS公式：Coordinate Systems](https://help.solidworks.com/2026/english/SolidWorks/sldworks/c_Coordinate_Systems.htm?id=23.7.4) — 部品・アセンブリの座標系。

ROSドキュメントのWeb表示がアクセス制限で開けない場合は、併記した公式GitHubソースを参照してください。本リポジトリ固有の部品対応や推奨作業順は、現ソース構造をもとにした手順であり、参考資料が本アームの寸法や校正を保証するものではありません。
