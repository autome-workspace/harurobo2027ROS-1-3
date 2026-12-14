#!/usr/bin/env bash
# Newreal の稼働中プロセスを安全順（SIGINT）で停止するスクリプト
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

stop_pattern() {
  local pattern="$1"
  local label="$2"
  local wait_sec="${3:-5}"
  local pids
  pids=$(pgrep -f "${pattern}" || true)
  if [[ -z "${pids}" ]]; then
    return 0
  fi
  echo "Stopping ${label}..."
  pkill -INT -f "${pattern}" 2>/dev/null || true
  local i
  for ((i = 0; i < wait_sec * 10; i++)); do
    if ! pgrep -f "${pattern}" >/dev/null 2>&1; then
      return 0
    fi
    sleep 0.1
  done
  echo "WARNING: ${label} did not exit on SIGINT; sending SIGKILL."
  pkill -KILL -f "${pattern}" 2>/dev/null || true
}

stop_pattern "${SCRIPT_DIR}/sensorsub[.]py" "sensorsub.py" 3
stop_pattern "${SCRIPT_DIR}/pump_rack_node[.]py" "pump_rack_node.py" 3
stop_pattern "${SCRIPT_DIR}/manual_drive[.]py" "manual_drive.py" 10
stop_pattern "${SCRIPT_DIR}/watchdog_stop[.]py" "watchdog_stop.py" 3
stop_pattern "${SCRIPT_DIR}/usb_camera[.]py" "usb_camera.py" 3
stop_pattern "${SCRIPT_DIR}/ld03_node[.]py" "ld03_node.py" 3
stop_pattern "game_controller_nod[e]" "game_controller_node" 3

echo "Newreal stack stopped. Turn drive power OFF if finished."
