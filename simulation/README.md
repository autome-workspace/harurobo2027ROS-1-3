# 春ロボ ROS 2 シミュレーション

セットアップ済みの Windows PC では、PowerShell から次の 1 行で練習を開始できます。

```powershell
wsl -d Ubuntu-24.04 -u haruros -- /home/haruros/sim
```

表示と操作の 2 画面が開いたら「Harurobo | 操作」をクリックします。起動した PowerShell は終了まで開いたままにしてください。終了は Ctrl+C、初期配置に戻すには終了後に同じコマンドを再実行します。

Ubuntu 24.04、ROS 2 Jazzy、Gazebo Harmonic。関東春ロボコン2027の競技フィールドで前後・左右・旋回を操作し、仮想 LiDAR で地図を作れる。

試作2号機の STEP を軽量化し、8 個の STL に分割した。CAD の +X を前方とし、車輪の下端を床に合わせた。配色は表示用。走行は機体座標系の速度指令による平面運動で、車輪の回転、モーター、CAN、スリップは未実装。衝突判定は台車の近似箱（0.53 × 0.50 × 0.16 m）のみ。仮想 LiDAR は自機を除外し、SLAM Toolbox は LiDAR とオドメトリを使う。仮想 IMU は `/imu/data` に配信する。

## アーム操作

シミュレーション起動後、別端末でリポジトリのルートから実行する。

```bash
source /opt/ros/jazzy/setup.bash
source simulation/install/setup.bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
ros2 run harurobo_sim arm_keys.py
```

上記の端末版は旧操作用。Windows では専用の操作ウィンドウを使用し、旧操作ノードは同時に起動しない。

| キー | 動作 |
|---|---|
| W / S | 前進 / 後退 |
| A / D | 左 / 右に平行移動 |
| Q / E | 左旋回 / 右旋回 |
| I / K | 前方アーム上端 / 下端 |
| J / L | 全開 / 全閉 |
| Y / H | サプライ上昇 / 下降（10 mm 刻み、長押しで連続） |

移動と旋回は同時入力できる。キーを離すか操作ウィンドウからフォーカスを外すと走行を停止する。前方アームは1回押すと端まで動く。

指令は `std_msgs/msg/Float64`（m）、関節位置は `/sim/joints`（`sensor_msgs/msg/JointState`）で確認できる。3 軸は直動関節で近似している。ストローク、質量、制御ゲインは試験用。空圧や歯車のかみ合いは再現しない。

### フロントを運ぶ

1. J で開き、K で下げる。車体原点から前方約 43 cm、右約 1.5 cm にフロント中心が来るように走行する。
2. 「把持可能」で L を押す。「保持中」に変わったら I で上げて走行する。
3. K で下げて昇降表示が 0 mm になったら J で離し、後退する。空中で開くと落下する。

Gazebo プラグインは前方の範囲、左右のずれ、高さ、傾き、爪の閉じ量を判定し、昇降リンクとフロントを一時的な固定関節で結ぶ。爪の摩擦や滑り、空圧による保持限界は計算しない。Operator.exe が押下中のキーを標準入力で ROS 2 ノード sim_operator に渡す。Practice.exe は表示専用。ビルド後にリポジトリのルートで `python3 simulation/test_grasp.py` を実行すると、別パーティションで運搬と解放を検証できる。

## フィールドの再現範囲

[関東春ロボコン2027 公式フィールド図面](https://kantouharurobo.com/static/haru/2027/KantouHaruRobocon_2027_Field_1.00.pdf) の平面図を基に、外形 7.000 × 6.924 m、木枠の幅 38 mm・高さ 89 mm、両チームのスタートゾーンとベースゾーン、4つのトレンチと白線を配置した。ロボットは赤のスタートゾーンからコート中央方向を向いて開始する。木枠を地図に捉えるため、仮想 LiDAR の走査面は床上 65 mm とした。

サプライは赤・青各15個の独立した動的な球。直径65 mm、質量60 g の均質球として、摩擦と減衰を仮設定している。台車の衝突箱で押し出せる。

キャンプとフロントには「キャンプ・フロント.step」を使用。上端外径295 mm、底面外径240 mm、高さ375 mm。指定品 [N-7876](https://www.monotaro.com/p/0394/6350/) の公称高さ350 mmより25 mm高い。衝突判定は底板と傾斜した20枚の側板で近似し、上から球が入る。キャンプは固定、フロント4個は可動。得点判定は未実装。

## Windows の軽量練習モード（この PC）

PowerShell から `wsl -d Ubuntu-24.04 -u haruros -- /home/haruros/sim` を実行する。表示と操作が別ウィンドウで起動する。操作だけ再起動する場合は PowerShell で `& "$env:LOCALAPPDATA\HaruroboPractice\Operator.exe"` を実行する。終了は起動端末の Ctrl+C または末尾に `stop` を付ける。表示だけ閉じた場合は PowerShell で `& "$env:LOCALAPPDATA\HaruroboPractice\Practice.exe"` を実行する。

ビューアーのホイールでズーム、左ドラッグで視点回転、スペースで車体追従と俯瞰を切り替える。操作キーは「Harurobo | 操作」に入力する。Gazebo の物理計算は WSL で動き、Windows の表示には軽量化したメッシュと位置データを使う。練習時は回収用のカメラと LiDAR を使用し、地図用の LiDAR と SLAM は停止する。地図を作る場合は練習モードを終了し、末尾に `headless` を付けて起動する。

### 赤側のサプライ自動回収

1. 車体を止め、操作画面のカメラで球の番号を確認する。一覧は左から順に番号、後方カメラの光軸からの角度、球中心までの水平距離を表示する。練習時は機体後方をコート中央に向けて開始する。W は機体前方、S はカメラ側への移動。カメラは車体原点から後ろ150 mm、右47 mm、高さ360 mmで、後方に向けて約31.5度下向きに固定。
2. 一覧で番号を選び「選択した球を自動回収」を押す。選択中と回収中は画像を固定する。選び直す場合は「再検出」を押す。
3. 操作画面にフォーカスを置いたまま「投入完了」を待つ。後方のパッドが球上に来るよう旋回・移動し、下降、吸着、上昇、赤キャンプへの正対・移動、上部ガイドに沿った前進、坂の上での解放、台車の後退、下降を行う。
4. Esc、停止ボタン、手動入力、フォーカス喪失で自動運転を中断する。停止時は吸着を保持する。「吸着解除・台車後退」で手動解放できる。空中で解放すると球が落ちる。

`sim_operator` 内の `supply_auto.py` は `/sim/image` の赤色領域と `/sim/ball_scan` の床上 32.5 mm の走査を照合する。カメラは 480×300、両センサーは 5 Hz。自己位置はシミュレーションの `/odom`、赤キャンプ中心は既知の座標 (-1.713, 0) m を使う。上部ガイドではラック台車と昇降アームが一緒に前方へ 約281 mm 移動する。昇降は最大 450 mm。吸着位置は車体中心から後方 200.623 mm、右 47 mm。解放した球はフロントアーム上の長さ 320 mm、幅 114 mm、傾斜約 8 度の側板付きの坂を転がる。これらの寸法と坂の形状はシミュレーション用の仮設定。吸着はパッド近傍の球と一時固定する近似で、負圧の計算はしない。`/sim/vacuum_state` は物理モデルから吸着と投入位置を確認する。

赤側スタート周辺の単球練習用。走行は直線移動と旋回で、経路上の障害物回避や移動した球の追跡は行わない。経路が塞がれている場合は中断して手動で位置を調整する。

通常の ROS 環境でも `ros2 launch harurobo_sim sim.launch.py field:=practice.sdf headless:=true` で練習用サーバーを起動できる。練習用ワールドはビルド時に kanto_2027.sdf から生成する。

## ビルドと起動

以下のコマンドはリポジトリのルートから実行する。Ubuntu 24.04 で Jazzy、colcon、初期化済みの rosdep を用意する。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths simulation/src --ignore-src -r -y
(cd simulation && colcon build --base-paths src)
source simulation/install/setup.bash
ros2 launch harurobo_sim sim.launch.py
```

以前の練習用フィールドは起動時に `field:=training.sdf` を指定すると選べる。GUI なしで起動する場合は `headless:=true` を付ける。仮想 LiDAR のレンダリングはヘッドレスでも有効。

## 端末から操作

別端末を開き、シミュレーション用の ROS ドメインを選択する。実機と区別するため、シミュレーションの launch はドメイン 87 とローカル探索を設定する。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=87 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
```

各コマンドを順番に実行する。値の符号を反転すると、後退・右移動・時計回りを確認できる。

```bash
# 前進
ros2 topic pub -r 10 -t 20 /cmd_vel/manual geometry_msgs/msg/TwistStamped \
  '{header: {frame_id: base_link}, twist: {linear: {x: 0.25}}}'

# 左への平行移動
ros2 topic pub -r 10 -t 20 /cmd_vel/manual geometry_msgs/msg/TwistStamped \
  '{header: {frame_id: base_link}, twist: {linear: {y: 0.25}}}'

# 反時計回りに旋回
ros2 topic pub -r 10 -t 20 /cmd_vel/manual geometry_msgs/msg/TwistStamped \
  '{header: {frame_id: base_link}, twist: {angular: {z: 0.4}}}'
```

### キーボードで操作する場合

別端末で上記の ROS ドメインを設定して実行する。必要なパッケージは `ros-jazzy-teleop-twist-keyboard`。

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -p stamped:=true -p frame_id:=base_link -p speed:=0.25 -p turn:=0.4 \
  -r cmd_vel:=/cmd_vel/manual
```

`i` と `,` で前後、`j` と `l` で旋回、Shift を押しながら `j` と `l` で左右移動、`k` で停止する。
`q`、`w`、`e` は端末側の速度設定を上げる。シミュレーションが受け付ける並進速度は斜め移動も含めて合計 0.25 m/s、旋回速度は 0.50 rad/s まで。

`/odom` で位置と向きを確認できる。指令が 0.30 秒間届かないと、シミュレーション側のノードが速度ゼロを送る。

## コントローラーから操作

既存の `harurobo_teleop` を使用する。コントローラーを PC に接続し、シミュレーションを以下のコマンドで起動し直す。実機動作と同時にコントローラーを使う場合は、実機側で同じコントローラーの使用を停止する。

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths real/manual_drive/src/harurobo_teleop --ignore-src -r -y
(cd real/manual_drive && colcon build --base-paths src --packages-select harurobo_teleop)
source real/manual_drive/install/setup.bash
source simulation/install/setup.bash
ros2 launch harurobo_sim sim.launch.py teleop:=true
```

スティックを中立にして L1 を離し、中立のまま L1 を押し直す。左スティックが前後・左右、右スティック横が旋回。L1 を離すと停止する。端末から速度指令を試すときは `teleop:=false` で起動する。

## 地図を作成して保存

起動時に `slam:=true` を付けて機体を走らせる。`teleop:=true` や `headless:=true` と併用できる。SLAM Toolbox はシミュレーション時刻を使い、`/map` を配信する。

別端末で上記のドメイン設定を行い、`rviz2 --ros-args -p use_sim_time:=true` を起動すると、Fixed Frame を `map` にして Map 表示から `/map` を確認できる。

再編集可能なポーズグラフを保存する。出力先のディレクトリは先に作成する。

```bash
mkdir -p "$HOME/harurobo-sim-maps"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/harurobo-sim-maps/kanto_2027'}"
```

`kanto_2027.posegraph` と `kanto_2027.data` が生成される。占有格子を PGM / YAML で出力する場合は、別途 `ros-jazzy-nav2-map-server` を導入し、同じ端末で `ros2 run nav2_map_server map_saver_cli -f "$HOME/harurobo-sim-maps/kanto_2027"` を実行する。
