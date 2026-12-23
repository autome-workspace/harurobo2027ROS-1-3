#!/usr/bin/env bash
# /joy + cylinder.py; default is preview. --live explicitly enables CAN.
set -eo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
for argument in "$@"; do
  case "${argument}" in
    -h|--help|--self-test|--check-config)
      exec python3 "${SCRIPT_DIR}/cylinder.py" "$@"
      ;;
  esac
done
# Fail before starting /joy if a mapping or required argument is missing.
python3 "${SCRIPT_DIR}/cylinder.py" --check-config "$@"

source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=53
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

if pgrep -f "game_controller_nod[e]|${SCRIPT_DIR}/cylinder[.]py" >/dev/null 2>&1; then
  echo "ERROR: /joy または cylinder.py が起動済みです。先に停止してください。" >&2
  exit 1
fi

LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"
JOY_PID=""
CYLINDER_PID=""
CLEANED_UP="false"

stop_child() {
  local child_pid="$1"
  if [[ -z "${child_pid}" ]] || ! kill -0 "${child_pid}" 2>/dev/null; then
    return 0
  fi
  pkill -INT -P "${child_pid}" 2>/dev/null || true
  kill -INT "${child_pid}" 2>/dev/null || true
  for _ in $(seq 1 50); do
    if ! kill -0 "${child_pid}" 2>/dev/null; then
      wait "${child_pid}" 2>/dev/null || true
      return 0
    fi
    sleep 0.1
  done
  pkill -KILL -P "${child_pid}" 2>/dev/null || true
  kill -KILL "${child_pid}" 2>/dev/null || true
  wait "${child_pid}" 2>/dev/null || true
}

cleanup() {
  if [[ "${CLEANED_UP}" == "true" ]]; then
    return 0
  fi
  CLEANED_UP="true"
  echo "== cylinder / joy 停止 =="
  stop_child "${CYLINDER_PID}"
  stop_child "${JOY_PID}"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "== PS4 コントローラー (/joy) 起動 =="
bash "${SCRIPT_DIR}/start_joy.sh" >"${LOG_DIR}/joy.log" 2>&1 &
JOY_PID=$!
sleep 0.3
if ! kill -0 "${JOY_PID}" 2>/dev/null; then
  cat "${LOG_DIR}/joy.log" >&2
  echo "ERROR: game_controller_node が起動直後に終了しました。" >&2
  exit 1
fi

echo "== cylinder.py 起動 =="
python3 -u "${SCRIPT_DIR}/cylinder.py" "$@" &
CYLINDER_PID=$!
wait "${CYLINDER_PID}"
