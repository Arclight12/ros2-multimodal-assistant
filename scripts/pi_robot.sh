#!/usr/bin/env bash
# Robot half of the split compute setup (Raspberry Pi). Starts the Zenoh router
# that the laptop nodes connect to, then the arm controller (the only node that touches the Arduino).
#   bash scripts/pi_robot.sh [serial_port]
# Without serial_port the arm controller runs in mock mode (no arm hardware needed).
set -euo pipefail
SERIAL_PORT=${1:-}
cd "$(dirname "$0")/.."

set +u
. /opt/ros/jazzy/setup.bash
. "$HOME/robot-venv/bin/activate"
. install/setup.bash
set -u
# ROS node scripts use the system python; expose the venv packages to them.
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages:${PYTHONPATH:-}"

export RMW_IMPLEMENTATION=rmw_zenoh_cpp
# 0 waits for the router instead of giving up while rmw_zenohd is still starting.
export ZENOH_ROUTER_CHECK_ATTEMPTS=0

ROUTER_PID=""
if pgrep -f rmw_zenohd >/dev/null; then
  echo "Zenoh router is already running; reusing it."
else
  ros2 run rmw_zenoh_cpp rmw_zenohd &
  ROUTER_PID=$!
  echo "Zenoh router started (pid ${ROUTER_PID}), listening on tcp/7447."
fi

# Stop only the router this script started.
cleanup() {
  if [ -n "${ROUTER_PID}" ]; then
    kill "${ROUTER_PID}" 2>/dev/null || true
    wait "${ROUTER_PID}" 2>/dev/null || true
  fi
}
trap cleanup EXIT

if [ -n "${SERIAL_PORT}" ]; then
  ros2 launch assistant_bringup robot.launch.py \
    mock_mode:=false \
    "serial_port:=${SERIAL_PORT}"
else
  ros2 launch assistant_bringup robot.launch.py mock_mode:=true
fi
