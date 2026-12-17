#!/usr/bin/env bash
# Newreal MVP 一括起動スクリプト
# 通常は引数なし（bash Newreal/start_robot.sh）だけで全システムを起動します。
# 終了時は Ctrl+C で全プロセスを安全停止します（非常時は別端末で stop_robot.sh）。
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"

# ============================================================
# 既定値（必要なときだけ下のコマンド引数で上書きできます）
# ============================================================
CAMERA_PORT=""          # 空なら /dev/v4l/by-id/* または /dev/video0 を自動選択
LIDAR_PORT=""           # 空なら自動探索（CP210x / /dev/ttyUSB0）。無ければスキップ
USE_LIDAR="auto"        # auto / true / false
CAMERA_WIDTH=640
CAMERA_HEIGHT=480
CAMERA_FPS=30.0
SLCAN_PORT="/dev/serial/by-id/usb-WeAct_Studio_USB2CANV2_ComPort_B245206F33A6-if00"
SLCAN_IF="slcan-pump"   # ポンプ＋ラック共用バス
USE_PUMP_RACK="auto"    # auto / true / false
PREVIEW_ONLY="false"    # --preview で CAN/モーターを起動せず /cmd_vel_preview で確認
SAVE_IMG="false"
VERBOSE="false"
# ============================================================

usage() {
  cat <<'EOF'
使い方: bash Newreal/start_robot.sh [オプション]
  引数なしで起動すると、カメラ・PS4・CAN足回り・ポンプ/ラック・ボール自動接近を一括起動します。

オプション:
  -c, --camera <device>   カメラデバイスを指定 (例: /dev/video0)
  -l, --lidar <device>    LiDAR (LD03) のシリアルポートを指定 (例: /dev/ttyUSB0)
      --no-lidar          LiDAR ノードを起動しない
      --pump-port <dev>   WeAct USB2CANV2 のシリアルパスを指定
      --no-pump-rack      ポンプ・ラックノード (slcan-pump) を起動しない
      --preview           CAN/モーターを起動せず /cmd_vel_preview 出力のみ確認する
      --save-img          labelingAll のデバッグ画像 (out_img.jpg) を保存する
      --verbose           labelingAll の詳細標準出力を有効にする
  -h, --help              このヘルプを表示する
EOF
}

while [[ $# -gt 0 ]]; do
  case "$1" in
    -c|--camera)
      CAMERA_PORT="${2:?--camera にデバイスパスを指定してください}"
      shift 2
      ;;
    -l|--lidar)
      LIDAR_PORT="${2:?--lidar にポートパスを指定してください}"
      USE_LIDAR="true"
      shift 2
      ;;
    --no-lidar)
      USE_LIDAR="false"
      shift
      ;;
    --pump-port)
      SLCAN_PORT="${2:?--pump-port にシリアルパスを指定してください}"
      USE_PUMP_RACK="true"
      shift 2
      ;;
    --no-pump-rack)
      USE_PUMP_RACK="false"
      shift
      ;;
    --preview)
      PREVIEW_ONLY="true"
      shift
      ;;
    --save-img)
      SAVE_IMG="true"
      shift
      ;;
    --verbose)
      VERBOSE="true"
      shift
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "ERROR: 不明なオプション: $1" >&2
      usage
      exit 1
      ;;
  esac
done

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=53
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

JOY_PID=""
CAM_PID=""
LIDAR_PID=""
WATCHDOG_PID=""
DRIVE_PID=""
PUMP_RACK_PID=""
SENSORSUB_PID=""
CLEANED_UP="false"

stop_pid() {
  local pid="$1"
  local sig="${2:-INT}"
  local wait_sec="${3:-5}"
  if [[ -z "${pid}" ]] || ! kill -0 "${pid}" 2>/dev/null; then
    return 0
  fi
  pkill "-${sig}" -P "${pid}" 2>/dev/null || true
  kill "-${sig}" "${pid}" 2>/dev/null || true
  local i
  for ((i = 0; i < wait_sec * 10; i++)); do
    if ! kill -0 "${pid}" 2>/dev/null; then
      return 0
    fi
    sleep 0.1
  done
  pkill -KILL -P "${pid}" 2>/dev/null || true
  kill -KILL "${pid}" 2>/dev/null || true
}

cleanup() {
  if [[ "${CLEANED_UP}" == "true" ]]; then
    return 0
  fi
  CLEANED_UP="true"
  echo ""
  echo "== システムを安全停止しています =="
  stop_pid "${SENSORSUB_PID}" INT 3
  stop_pid "${PUMP_RACK_PID}" INT 3
  # manual_drive.py は SIGINT でモーター無効化と watchdog への done 送信を行う
  stop_pid "${DRIVE_PID}" INT 10
  stop_pid "${WATCHDOG_PID}" INT 3
  stop_pid "${CAM_PID}" INT 3
  stop_pid "${LIDAR_PID}" INT 3
  stop_pid "${JOY_PID}" INT 3
  echo "停止完了。終了時は必要に応じて非常停止／駆動電源OFFを確認してください。"
}
trap cleanup INT TERM EXIT

echo "== 二重起動チェック =="
if pgrep -f "${SCRIPT_DIR}/manual_drive[.]py|${SCRIPT_DIR}/watchdog_stop[.]py|${SCRIPT_DIR}/sensorsub[.]py|${SCRIPT_DIR}/pump_rack_node[.]py" >/dev/null 2>&1; then
  echo "ERROR: すでに Newreal のプロセスが起動しています。先に bash Newreal/stop_robot.sh を実行してください。" >&2
  exit 1
fi

# カメラデバイス解決（外付けUSBカメラを優先し、無ければ内蔵カメラ等へフォールバック）
if [[ -z "${CAMERA_PORT}" ]]; then
  for candidate in /dev/v4l/by-id/*-video-index0; do
    if [[ -e "${candidate}" ]]; then
      case "${candidate}" in
        *Bison*|*Integrated*|*Chicony*|*Azurewave*|*Realtek*) continue ;;
      esac
      CAMERA_PORT="${candidate}"
      break
    fi
  done
fi
if [[ -z "${CAMERA_PORT}" ]]; then
  for candidate in /dev/v4l/by-id/*-video-index0 /dev/video0; do
    if [[ -e "${candidate}" ]]; then
      CAMERA_PORT="${candidate}"
      break
    fi
  done
fi
if [[ -z "${CAMERA_PORT}" ]] || [[ ! -e "${CAMERA_PORT}" ]]; then
  echo "ERROR: カメラデバイスが見つかりません。接続を確認するか --camera /dev/video0 を指定してください。" >&2
  exit 1
fi
echo "カメラ: ${CAMERA_PORT}"

# LiDAR デバイス解決（任意）
if [[ "${USE_LIDAR}" == "auto" ]]; then
  for candidate in /dev/serial/by-id/*CP210* /dev/serial/by-id/*Silicon_Labs* /dev/ttyUSB0; do
    if [[ -e "${candidate}" ]]; then
      LIDAR_PORT="${candidate}"
      USE_LIDAR="true"
      break
    fi
  done
  if [[ "${USE_LIDAR}" != "true" ]]; then
    echo "INFO: LiDAR デバイスが自動検出されないためスキップします（必要な場合は --lidar /dev/tty... を指定）。"
    USE_LIDAR="false"
  fi
elif [[ "${USE_LIDAR}" == "true" ]] && [[ ! -e "${LIDAR_PORT}" ]]; then
  echo "ERROR: 指定された LiDAR ポートが見つかりません: ${LIDAR_PORT}" >&2
  exit 1
fi

# CAN 確認と自動有効化
if [[ "${PREVIEW_ONLY}" != "true" ]]; then
  echo "== can0 確認 =="
  if ! ip link show dev can0 >/dev/null 2>&1; then
    echo "ERROR: can0 が見つかりません。USB-CAN (CANable) の接続を確認してください。" >&2
    exit 1
  fi
  if ! ip -details link show dev can0 2>/dev/null | grep -q "ONE-SHOT> state ERROR-ACTIVE"; then
    echo "can0 を 1Mbps / ONE-SHOT で有効化します (sudo 権限が必要になる場合があります)..."
    sudo ip link set dev can0 down
    sudo ip link set dev can0 up type can bitrate 1000000 one-shot on restart-ms 0
  fi
  if ! ip -details link show dev can0 2>/dev/null | grep -q "ONE-SHOT> state ERROR-ACTIVE"; then
    echo "ERROR: can0 が ONE-SHOT / ERROR-ACTIVE になりませんでした。" >&2
    exit 1
  fi

  if [[ "${USE_PUMP_RACK}" != "false" ]]; then
    echo "== ${SLCAN_IF} (ポンプ・ラック) 確認 =="
    if ip link show dev "${SLCAN_IF}" >/dev/null 2>&1; then
      if ! ip link show dev "${SLCAN_IF}" 2>/dev/null | grep -q "UP"; then
        echo "${SLCAN_IF} を UP にします (sudo 権限が必要になる場合があります)..."
        sudo ip link set dev "${SLCAN_IF}" up
      fi
      USE_PUMP_RACK="true"
    elif [[ -e "${SLCAN_PORT}" ]]; then
      echo "WeAct USB2CANV2 (${SLCAN_PORT}) から ${SLCAN_IF} を作成・有効化します..."
      sudo slcand -o -c -s8 "${SLCAN_PORT}" "${SLCAN_IF}"
      sleep 0.3
      sudo ip link set dev "${SLCAN_IF}" up
      USE_PUMP_RACK="true"
    else
      if [[ "${USE_PUMP_RACK}" == "true" ]]; then
        echo "ERROR: 指定された WeAct USB2CANV2 が見つかりません: ${SLCAN_PORT}" >&2
        exit 1
      fi
      echo "INFO: WeAct USB2CANV2 が見つからないためポンプ・ラックノードをスキップします。"
      USE_PUMP_RACK="false"
    fi

    if [[ "${USE_PUMP_RACK}" == "true" ]] && ! ip link show dev "${SLCAN_IF}" 2>/dev/null | grep -q "UP"; then
      echo "ERROR: ${SLCAN_IF} が UP になりませんでした。" >&2
      exit 1
    fi
  fi
fi

echo "== PS4 コントローラー (/joy) 起動 =="
ros2 run joy game_controller_node --ros-args \
  -r __node:=game_controller \
  --params-file "${SCRIPT_DIR}/stage_a.yaml" \
  >"${LOG_DIR}/joy.log" 2>&1 &
JOY_PID=$!

echo "== USB カメラ起動 =="
: >"${LOG_DIR}/camera.log"
python3 -u "${SCRIPT_DIR}/usb_camera.py" --ros-args \
  -p "device:=${CAMERA_PORT}" \
  -p "width:=${CAMERA_WIDTH}" \
  -p "height:=${CAMERA_HEIGHT}" \
  -p "fps:=${CAMERA_FPS}" \
  >"${LOG_DIR}/camera.log" 2>&1 &
CAM_PID=$!

ready_cam="false"
for _ in $(seq 1 50); do
  if ! kill -0 "${CAM_PID}" 2>/dev/null; then
    cat "${LOG_DIR}/camera.log" >&2
    echo "ERROR: usb_camera.py が起動直後に終了しました。" >&2
    exit 1
  fi
  if grep -q "Opened camera" "${LOG_DIR}/camera.log" 2>/dev/null; then
    ready_cam="true"
    break
  fi
  sleep 0.1
done
if [[ "${ready_cam}" != "true" ]]; then
  cat "${LOG_DIR}/camera.log" >&2
  echo "ERROR: usb_camera.py の起動確認がタイムアウトしました。" >&2
  exit 1
fi

if [[ "${USE_LIDAR}" == "true" ]]; then
  echo "== LD03 LiDAR 起動 (${LIDAR_PORT}) =="
  python3 -u "${SCRIPT_DIR}/ld03_node.py" --ros-args \
    -p "port:=${LIDAR_PORT}" \
    >"${LOG_DIR}/lidar.log" 2>&1 &
  LIDAR_PID=$!
fi

if [[ "${PREVIEW_ONLY}" != "true" ]]; then
  echo "== 独立ウォッチドッグ (3.0s) 起動 =="
  : >"${LOG_DIR}/watchdog.log"
  python3 -u "${SCRIPT_DIR}/watchdog_stop.py" \
    >"${LOG_DIR}/watchdog.log" 2>&1 &
  WATCHDOG_PID=$!

  ready_wd="false"
  for _ in $(seq 1 50); do
    if ! kill -0 "${WATCHDOG_PID}" 2>/dev/null; then
      cat "${LOG_DIR}/watchdog.log" >&2
      echo "ERROR: watchdog_stop.py が起動直後に終了しました。" >&2
      exit 1
    fi
    if grep -q "waiting for the first heartbeat" "${LOG_DIR}/watchdog.log" 2>/dev/null; then
      ready_wd="true"
      break
    fi
    sleep 0.1
  done
  if [[ "${ready_wd}" != "true" ]]; then
    cat "${LOG_DIR}/watchdog.log" >&2
    echo "ERROR: watchdog_stop.py の待機確認がタイムアウトしました。" >&2
    exit 1
  fi

  echo "== 足回り CAN ドライバー起動 (L1なし・MVPモード) =="
  : >"${LOG_DIR}/drive.log"
  python3 -u "${SCRIPT_DIR}/manual_drive.py" --execute-powered-robot-estop-ready \
    >"${LOG_DIR}/drive.log" 2>&1 &
  DRIVE_PID=$!

  ready_drv="false"
  for _ in $(seq 1 100); do
    if ! kill -0 "${DRIVE_PID}" 2>/dev/null; then
      cat "${LOG_DIR}/drive.log" >&2
      echo "ERROR: manual_drive.py の起動に失敗しました（can0・モーター電源・IDを確認してください）。" >&2
      exit 1
    fi
    if grep -q "READY: MVP drive" "${LOG_DIR}/drive.log" 2>/dev/null; then
      ready_drv="true"
      break
    fi
    sleep 0.1
  done
  if [[ "${ready_drv}" != "true" ]]; then
    cat "${LOG_DIR}/drive.log" >&2
    echo "ERROR: manual_drive.py が READY になりませんでした。" >&2
    exit 1
  fi

  if [[ "${USE_PUMP_RACK}" == "true" ]]; then
    echo "== ポンプ・ラックノード起動 (${SLCAN_IF}) =="
    : >"${LOG_DIR}/pump_rack.log"
    python3 -u "${SCRIPT_DIR}/pump_rack_node.py" --interface "${SLCAN_IF}" \
      >"${LOG_DIR}/pump_rack.log" 2>&1 &
    PUMP_RACK_PID=$!

    ready_pr="false"
    for _ in $(seq 1 50); do
      if ! kill -0 "${PUMP_RACK_PID}" 2>/dev/null; then
        cat "${LOG_DIR}/pump_rack.log" >&2
        echo "ERROR: pump_rack_node.py が起動直後に終了しました。" >&2
        exit 1
      fi
      if grep -q "PumpRackNode started" "${LOG_DIR}/pump_rack.log" 2>/dev/null; then
        ready_pr="true"
        break
      fi
      sleep 0.1
    done
    if [[ "${ready_pr}" != "true" ]]; then
      cat "${LOG_DIR}/pump_rack.log" >&2
      echo "ERROR: pump_rack_node.py の起動確認がタイムアウトしました。" >&2
      exit 1
    fi
    sleep 0.25
  fi
fi

PUMP_RACK_LOG_LINE=0
flush_pump_rack_notices() {
  if [[ "${PREVIEW_ONLY}" == "true" ]] || [[ "${USE_PUMP_RACK}" != "true" ]]; then
    return 0
  fi
  local log_file="${LOG_DIR}/pump_rack.log"
  if [[ ! -f "${log_file}" ]]; then
    return 0
  fi
  local total_lines
  total_lines=$(wc -l < "${log_file}")
  if (( total_lines <= PUMP_RACK_LOG_LINE )); then
    return 0
  fi
  local start_line=$((PUMP_RACK_LOG_LINE + 1))
  sed -n "${start_line},${total_lines}p" "${log_file}" | while IFS= read -r line; do
    case "${line}" in
      *"[WARN]"*|*"[ERROR]"*|*"CAN E-stop解除"*|*"正常復帰"*)
        echo "[pump_rack] ${line}" >&2
        ;;
    esac
  done
  PUMP_RACK_LOG_LINE="${total_lines}"
}

SENSORSUB_ARGS=()
if [[ "${PREVIEW_ONLY}" != "true" ]]; then
  SENSORSUB_ARGS+=(--cmd-vel)
fi
if [[ "${SAVE_IMG}" == "true" ]]; then
  SENSORSUB_ARGS+=(--save-img)
fi
if [[ "${VERBOSE}" == "true" ]]; then
  SENSORSUB_ARGS+=(--verbose)
fi

echo "== 統合制御・ボール自動接近ノード起動 =="
python3 -u "${SCRIPT_DIR}/sensorsub.py" "${SENSORSUB_ARGS[@]}" &
SENSORSUB_PID=$!

echo ""
echo "起動完了！"
echo "  PS4 スティック : 手動移動（L1不要）"
echo "  △ ボタン       : ボール自動接近開始（未検出時は右回転探索 → 目標範囲へ旋回 → None連続N回まで直進）"
echo "  × ボタン       : 自動接近を中止して手動へ戻る"
if [[ "${PREVIEW_ONLY}" != "true" ]] && [[ "${USE_PUMP_RACK}" == "true" ]]; then
  echo "  R1 ボタン      : ポンプ ON/OFF 切替（slcan-pump ch4）"
  echo "  十字キー       : ラック移動（上下=縦ch2 / 左右=前後ch3）"
  echo "  OPTIONS ボタン : CAN E-stop 解除（0x001 送信・十字キーを離して押す）"
fi
echo "  Ctrl+C         : 全プロセス安全停止（ログ保存先: ${LOG_DIR}）"
echo ""
flush_pump_rack_notices

while kill -0 "${SENSORSUB_PID}" 2>/dev/null; do
  if [[ "${PREVIEW_ONLY}" != "true" ]]; then
    if ! kill -0 "${DRIVE_PID}" 2>/dev/null; then
      echo "ERROR: manual_drive.py が予期せず終了しました。ログ: ${LOG_DIR}/drive.log" >&2
      exit 1
    fi
    if ! kill -0 "${WATCHDOG_PID}" 2>/dev/null; then
      echo "ERROR: watchdog_stop.py が予期せず終了しました。ログ: ${LOG_DIR}/watchdog.log" >&2
      exit 1
    fi
    if [[ "${USE_PUMP_RACK}" == "true" ]]; then
      flush_pump_rack_notices
      if ! kill -0 "${PUMP_RACK_PID}" 2>/dev/null; then
        echo "ERROR: pump_rack_node.py が予期せず終了しました。ログ: ${LOG_DIR}/pump_rack.log" >&2
        exit 1
      fi
    fi
  fi
  sleep 0.5
done
wait "${SENSORSUB_PID}" || true
