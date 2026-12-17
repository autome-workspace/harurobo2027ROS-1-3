# Newrealの使い方


bashでstart_robot.shを実行する。引数は以下の通り。


| 短縮 | オプション | 説明|
| --- | --- | --- |
|  -c  |--camera <device>  |  カメラデバイスを指定 (例: /dev/video0) |
|  -l  |--lidar <device>   |  LiDAR (LD03) のシリアルポートを指定 (例: /dev/ttyUSB0) |
|      |--no-lidar         |  LiDAR ノードを起動しない |
|      |--preview          |  CAN/モーターを起動せず /cmd_vel_preview 出力のみ確認する |
|      |--save-img         |  labelingAll のデバッグ画像 (out_img.jpg) を保存する |
|      |--verbose          |  labelingAll の詳細標準出力を有効にする |
|  -h  |--help             |  このヘルプを表示する |

# PS4コントローラーでのRobotの操作方法



| 操作 | 内部配列 | 値の向き | ロボットの動き・最大速度 |
| --- | --- | --- | --- |
| 左スティック 上下 | `axes[1]` | 上 `+` / 下 `-` | 前進・後退（最大 `±0.25 m/s`） |
| 左スティック 左右 | `axes[0]` | 左 `+` / 右 `-` | 左・右への平行移動（最大 `±0.25 m/s`） |
| 右スティック 左右 | `axes[2]` | 左 `+` / 右 `-` | その場旋回（左回り `+` / 右回り `-`、最大 `±0.50 rad/s`） |

| ボタン | 内部配列 | 機能・タイミング |
| --- | --- | --- |
| △ ボタン | `buttons[3]` | ボール自動接近を開始<br>（`MANUAL` のときに押すと、①自動旋回 → ②直進接近 を開始） |
| × ボタン | `buttons[0]` | ボール自動接近を中止・終了<br>（自動旋回中・前進中のいつでも即停止して `MANUAL` に復帰） |
| R1 ボタン | `buttons[10]` | ポンプ ON/OFF 切替（`slcan-pump` ch4） |
| 十字キー | `buttons[11..14]` | ラック移動（上下=縦 ch2 / 左右=前後 ch3） |
| OPTIONS ボタン | `buttons[6]` | CAN E-stop 解除（`0x001` 送信。十字キーを離した状態で押す） |

## ファイル毎の役割

重要度順

#### start_robot.sh
bashでstart_robot.shとすることで起動する実行ファイル。

#### sensorsub.py
webカメラ画像とLiDARからのデータを購読(subscribe)するノードおよび司令塔的な役割を果たすファイル。
webカメラ画像はBesteffortで配信されていることに注意する。
SensorSubscriberクラスのprocess関数にセンサー情報を受け取った際の処理を記述する。

#### hoge.py
labelingAllがhsvを受け取り赤いボールの座標と許容誤差(画像サイズの5%)をタプル型で返す。
OpenCVを用いてボールを検出している。検出しなくなった場合は環境に応じて
np.array([色相(H:0-180), 彩度(S:0-255), 明度(V:0-255)])を調整する。

## 開発の中で発見したこと