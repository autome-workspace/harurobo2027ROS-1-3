# シリンダー操作（プレビュー・CAN実機出力）

`cylinder.py` は独立したROS 2ノードです。カメラ、足回り、ポンプ・ラックは起動しません。
`start_robot.sh` への登録はありません。コマンドは機体側のLinux・ROS 2 Jazzyで実行してください。
以下は `Newreal` 内からの例です。

## 従来のログ表示

```bash
bash ./start_cylinder_sequence.sh
```

引数なしではCANソケットを開きません。L1を一度離してから押すと、横を閉じる → 縦を上げる → 縦を下げる → 横を開く、の順にログを表示します。
長押しでは進みません。L1は既定で `buttons[9]`、入力トピックは `/joy` です。

## 基板の仕様

提供された `main.cpp` に合わせ、標準CAN ID `0x2C0`、DLC 8、データ先頭4バイトをCH1〜4（整数0/1）、残り4バイトを0として送ります。
送信周期は20ms（50Hz）です。基板は100ms受信がないと全GPIOをLOWにします。
CH1/2/3/4は基板GPIO 4/5/7/6に対応します。GPIOと実際の弁・動作方向の対応は未確認です。

実機出力には `--live` と `--interface` を明示します。
CAN ID `0x2C0` と、PC側の接続名 `can0` / `slcan-pump` は別のものです。
`start_robot.sh` では足回りが `can0`、ポンプ・ラックが `slcan-pump` ですが、シリンダー基板の接続先は分かりません。
このプログラムはCANインターフェースの作成や通信速度の変更を行いません。基板につながるインターフェースを1MbpsでUPにしておく必要があります。

既存インターフェースの確認（受信・設定参照のみ）:

```bash
ip -details link show type can
```

## 配線確認：1チャンネルずつ

通電・無通電のどちらでも、弁の仕様によりシリンダーが動く可能性があります。
短い通電でも全ストローク動く場合があり、LOWは停止やエア抜きを保証しません。
作業者が可動範囲から離れ、エア供給を止められる状態で実施してください。
他の制御プログラムを停止し、同じIDを他から送信しないでください。

以下の `can0` は、実際に基板がつながるインターフェース名に置き換えます。

```bash
bash ./start_cylinder_sequence.sh --live --interface can0 --test-channel 1
```

1. 起動時は全出力LOW。L1を一度離す。
2. L1を押している間だけCH1をHIGH。他の3チャンネルはLOW。
3. L1を離す、または0.5秒経過すると全出力LOW。押し続けても再通電しない。
4. 終了はCtrl+C。CH2〜4は `--test-channel 2` などに変更して、1つずつ起動する。

`--test-seconds 0.2` などで上限を短くできます（最大0.5秒）。
通電中とLOWに戻したときの動きを記録し、電磁弁の型番と合わせて確認してください。
このモードは弁の種類や動作完了を判定しません。複ソレノイド弁はOFFでも位置を保持する場合があります。

## 配線確認後：4段階の実機操作

`cylinder_mapping.example.json` は、CH1=横（1で閉じる）、CH2=縦（1で上がる）、CH3/4=未使用、という**仮の例**です。
配線の事実を示す設定ではありません。そのまま実機で使わないでください。

```bash
cp cylinder_mapping.example.json cylinder_mapping.json
```

`cylinder_mapping.json` の4つの配列を、確認済みのCH1〜4の出力へ変更します。
各配列は「その段階で保持する出力」の4つの整数0/1です。別の段階の出力へ置き換わるまで20ms周期で再送します。
未使用チャンネルも必ず0にしてください。パルス専用コイルの駆動や動作完了待ちは実装していません。
弁が連続通電に対応すること、同時通電禁止のコイルを同時に1にしないことを確認してください。

まず送信なしで設定を確認:

```bash
bash ./start_cylinder_sequence.sh --mapping ./cylinder_mapping.json
```

実際の初期姿勢を「横が開いている・縦が下がっている」に合わせてから起動:

```bash
bash ./start_cylinder_sequence.sh --live --interface can0 --mapping ./cylinder_mapping.json
```

起動時は全出力LOWで、設定に書いた初期位置へ自動では動かしません。
L1を一度離してから押すと1段階進みます。シーケンスモードはL1を離しても選択した出力を保持します。
ログは要求した目標と送信内容であり、実際の姿勢や基板での受信成功を示しません。
提供された基板ファームウェアにはCANの受信応答や位置センサーの報告がありません。

## 異常・終了時

- `/joy` の途絶150ms以上、不正／古い入力、制御周期の80ms以上の遅延を検知すると、実機モードは全出力LOWに固定します。
- 入力が復帰しても再通電しません。原因と実際の姿勢を確認してプロセスを再起動してください。
- CAN送信エラー時はプロセスを終了します。終了時に全出力LOWの送信を試みますが、通信断では届きません。
- Ctrl+C/SIGTERM時も全出力LOWを送って終了します。強制終了時は基板側の100msタイムアウトに依存します。
- LOWに戻すことで機械が動く場合があります。これは機械的な非常停止の代替ではありません。
- 同じインターフェースに対する本プログラムの二重起動はロックで拒否します。他ソフトからの競合送信は検出できません。

## オフライン確認

ROS不要・CAN出力なし:

```bash
python3 cylinder.py --self-test
python3 cylinder.py --check-config --live --interface can0 --test-channel 1
```

既存 `/joy` を利用する場合は一括起動スクリプトを使わず、別端末で直接起動してください。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=53
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 cylinder.py --live --interface can0 --test-channel 1
```
