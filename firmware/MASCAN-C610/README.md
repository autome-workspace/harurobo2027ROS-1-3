# MAS-CAN → C610 変換ファームウェア

Dual_CAN-RP2040Zero.ver2.0専用。CAN1のMAS-CAN v1指令を受け、CAN2のDJI C610を制御する。RP2040-Zero（2 MB Flash）、Arduino-Pico、120 MHzで動作する。

## 配線

| 接続先 | 基板上の接続 | RP2040のGPIO |
|---|---|---|
| MAS-CAN主制御 | CAN1 / J1（RJ45） | TX=GP29、RX=GP28 |
| C610 | CAN2 / J2・U3 | TX=GP3、RX=GP4 |

KiCad回路図とproduction/netlist.ipcで確認した。J1は7番CANH、8番CANL、3・6番GND、4・5番5 V。J2は3番CANH、4番CANL。U3は1番CANL、2番CANH。

CAN1とCAN2は別々のバスとして配線し、それぞれ1 Mbps・両端120 Ωとする。SW1がCAN1、SW2がCAN2の終端抵抗切り替え。CANH同士・CANL同士を接続する。基板のトランシーバーには5 Vと3.3 Vが必要。共通GNDも接続する。C610は別途24 V電源とM2006の3相線・センサー線を接続する。RJ45の5 Vに24 Vを入れない。

## 初期設定

`platformio.ini`のbuild_flagsで変更する。

| 設定 | 初期値 | 意味 |
|---|---|---|
| MD_FIRST_CH | 0 | MAS側の先頭ch（0始まり） |
| MOTOR_COUNT | 1 | 制御台数（1～4） |
| C610_FIRST_ID | 1 | C610側の先頭ID（1始まり） |

連続するMAS chを連続するC610 IDへ割り当てる。例：MOTOR_COUNT=4ならch 0～3 → ID 1～4。ID 5～8も設定可能だが、1～4と5～8の境界をまたぐ設定はコンパイルで拒否する。同じDJI指令グループの未使用IDには電流0を送るため、その4台のグループを他の制御機と共用しない。

工場初期値は電流上限1000 mA、減速比36、CPR=8192、速度上限100出力軸rpm、Kp=36 mA/rpm・Ki=108 mA/(rpm・s)・Kd=0。ゲインと上限は実機に合わせて調整する。MAS設定33で電流上限を変更可能、ファーム上限は10000 mA。設定37で減速比を変更できる。速度指令・FBは出力軸rpmで、C610のローターrpmを減速比で割って扱う。

## 書き込み

```powershell
pio run
pio run -t upload
pio device monitor -b 115200
```

初回はBOOTボタンを押しながらUSBを接続し、生成した `.pio/build/rp2040zero/firmware.uf2` をRPI-RP2ドライブへコピーしてもよい。

この作業環境では外部ネットワークと共有PlatformIO領域への書き込みが制限されるため、既存の同一プラットフォーム・ツールを`.pio-core`から参照してビルド検証した。通常の環境は上記の`pio run`で依存するプラットフォームを取得できる。MASノードとACAN2040は`lib/`に同梱している。

## 動作確認

1. C610のIDを1に設定し、電源を入れる。基板のUSBログで`FB=OK`を確認する。
2. 主制御に `examples/mas_host/mas_host.ino` を書く。このサンプルはESP32のMAS主制御（TX=5、RX=4）用。主制御が別基板ならピンとビルド設定を合わせる。
3. 主制御のシリアルで`g`を送ると、出力軸10 rpmを3秒間指令する。`s`で速度0、`e`でE-stop、`c`で解除。解除後は`g`を送り直す。

主制御はMAS_CAN_Library v1.0.0を使い、`can.update()`を毎ループ呼ぶ。Host APIの`setSpeed()`はrad/s、`setCurrent()`はA。CANフレーム上の単位と異なる。単位の設定48・49はHostが設定する。

生フレームで試す場合は設定48・49にfloat32の1.0 (`3F 80 00 00`)を書き、成功応答を確認する。その後、SYNC（0x002、DLC4、起動からのµs）を20 Hz、速度指令0x218・DLC2・data=`00 0A`を100 Hzで送るとch 0に出力軸10 rpmを指令する。電流指令は0x210で、`01 F4`なら500 mA。起動後200 msの猶予が終わってから指令する。

## 対応範囲・停止動作

- 電流指令・速度PID制御、設定要求/応答、UID、起動通知、MASフィードバックに対応。
- MAS指令が100 ms途絶すると電流0。C610のFBが100 ms途絶した場合も該当モーターへ電流0。
- E-stop 0x000はRTR・DLC不問でラッチする。解除は0x001、DLC3、`63 6C 72`。解除後は新しい指令を待つ。
- C610送信のACKが10 ms得られない、受信キューが溢れる、制御ループが20 ms以上遅れる場合もラッチ停止。配線と電源の確認後、MAS側からE-stopを解除する。C610より先に基板を起動した場合も解除が必要になることがある。
- 停止時は送信待ちの古い電流指令を破棄する。C610の停止は電流0による空転で、短絡ブレーキ・位置保持には対応しない。
- duty・位置指令は未対応として停止する。設定34=1（ブレーキ）、38=1（転流と独立したエンコーダ反転）、36の8192以外のCPRは結果4で拒否する。方向の反転は設定32を使う。
- 保存・初期化でFlashへ書く際はラッチ停止する。処理後にE-stop解除と新しい指令が必要。
- 位置は角度差分から積算し、出力軸1回転=65536、24 bitで折り返す。FB途絶中の回転数・回転方向は復元できない。通信復帰後も途絶前の位置カウンターから継続する。
- 基板種別は公式番号未割り当てのため予約種別0・版1を返す。
- 双方のPIOをCANに専有するため、PIOを使うLED・サーボ等を追加しない。

実機の回転・配線・PID調整は未検証。最初は無負荷で確認する。

## 参照

- ユーザー指定の `autome-standard-electric/docs/MAS/CANプロトコル/main.md`（MAS-CAN v1）。
- `Dual_CAN-RP2040Zero.ver2.0.kicad_sch` と `production/netlist.ipc`。
- [DJI C610 User Guide](https://rm-static.djicdn.com/tem/17348/RoboMaster%20C610%20Brushless%20DC%20Motor%20Speed%20Controller%20User%20Guide.pdf)。
- [MAS_CAN_Library](https://github.com/autome-workspace/MAS_CAN_Library)、commit `6b2245c79fd688c97c6ec19bdd8967391927dac2`。`lib/mas-node`はnodeとcoreをコピーし、減速比・ゲインの初期値、duty非対応、保護時のFB無効bitを追加。
- [ACAN2040](https://github.com/obdevel/ACAN2040) 1.0.6。Arduino-Pico 6でのCMSISマクロ重複を避けるため、SDKのsyncヘッダーとIRQ番号へ変更。ライセンスは`lib/ACAN2040/LICENSE`（GPLv3）。
