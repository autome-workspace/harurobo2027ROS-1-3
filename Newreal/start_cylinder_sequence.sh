#!/usr/bin/env bash
# PS4 コントローラー (/joy) と cylinder.py を同時起動するスクリプト
# 終了時は Ctrl+C で両プロセスを安全停止します。
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=53
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

if pgrep -f "game_controller_nod[e]|${SCRIPT_DIR}/cylinder[.]py" >/dev/null 2>&1; then
  echo "ERROR: すでに /joy または cylinder.py が起動しています。先に停止してください。" >&2
  exit 1
fi

JOY_PID=""
CLEANED_UP="false"

cleanup() {
  if [[ "${CLEANED_UP}" == "true" ]]; then
    return 0
  fi
  CLEANED_UP="true"
  if [[ -n "${JOY_PID}" ]] && kill -0 "${JOY_PID}" 2>/dev/null; then
    echo ""
    echo "== /joy ノードを停止しています =="
    pkill -INT -P "${JOY_PID}" 2>/dev/null || true
    kill -INT "${JOY_PID}" 2>/dev/null || true
    for _ in $(seq 1 30); do
      if ! kill -0 "${JOY_PID}" 2>/dev/null; then
        return 0
      fi
      sleep 0.1
    done
    pkill -KILL -P "${JOY_PID}" 2>/dev/null || true
    kill -KILL "${JOY_PID}" 2>/dev/null || true
  fi
}
trap cleanup INT TERM EXIT

echo "== PS4 コントローラー (/joy) 起動 =="
: >"${LOG_DIR}/joy.log"
bash "${SCRIPT_DIR}/start_joy.sh" >"${LOG_DIR}/joy.log" 2>&1 &
JOY_PID=$!

sleep 0.3
if ! kill -0 "${JOY_PID}" 2>/dev/null; then
  cat "${LOG_DIR}/joy.log" >&2
  echo "ERROR: game_controller_node が起動直後に終了しました。" >&2
  exit 1
fi

echo "== cylinder.py 起動 =="
python3 -u "${SCRIPT_DIR}/cylinder.py" "$@"
