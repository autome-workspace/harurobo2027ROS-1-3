# ROS 2 構築プロジェクト

作業環境は Ubuntu 24.04 と ROS 2 Jazzy。

## Windows でシミュレーションを開始する

セットアップ済みの練習用 PC で PowerShell を開き、次のコマンドを実行します。作業フォルダはどこでも構いません。

```powershell
wsl -d Ubuntu-24.04 -u haruros -- /home/haruros/sim
```

PowerShell を開いたまま、**Harurobo | Practice**（表示）と **Harurobo | 操作**（操作）の 2 画面が開くのを待ちます。操作画面をクリックして WASD で移動、Q / E で旋回します。カメラは後ろ向きなので、映像の方向へ進むキーは **S** です。

終了するには起動した PowerShell で Ctrl+C を押します。起動端末が見つからない場合は、別の PowerShell から停止できます。

```powershell
wsl -d Ubuntu-24.04 -u haruros -- /home/haruros/sim stop
```

この方法は WSL 内の起動スクリプトと Windows 用アプリを導入済みの PC 向けです。リポジトリをクローンしただけの環境では使えません。[操作方法・自動回収・Ubuntu でのビルド手順](simulation/README.md)も参照してください。

## フォルダ構成

| フォルダ | 内容 |
| --- | --- |
| [real/](real/) | 実機の IMU、LiDAR、地図作成、コントローラー操作、[ボール自動接近](real/src/ball_auto_approach/README.md) |
| [ros2_control_center/](ros2_control_center/) | 日本語の起動管理GUI、カメラ設定、内部・外部較正への入口 |
| [simulation/](simulation/) | Gazebo での走行、コントローラー操作、地図作成 |
| [docs/](docs/) | [PC セットアップ](docs/setup.md)と[実機の引き継ぎ](docs/handover.md) |

実機側の変更は `real/`、シミュレーション側の変更は `simulation/` に置く。設定、スクリプト、引き継ぐ地図は Git で管理する。各ワークスペースの `build/`、`install/`、`log/` は各 PC で生成する。

作業時は、変更した設定、確認に使った機材と手順、結果、残作業を [引き継ぎ記録](docs/handover.md)に追記する。

最新の作業まとめ: [2026-11-28 開発記録](docs/progress-2026-11-28.md)。AMT102-CAN受信、指定距離PID移動、横ずれ補正、GUI・較正の改善を記録しています。[エンコーダー受信](real/src/amt102_can/README.md)、[Control Center](ros2_control_center/README.md)、[カメラ・LiDAR外部較正](real/src/camera_lidar_calibration/README.md)に詳しい手順があります。
