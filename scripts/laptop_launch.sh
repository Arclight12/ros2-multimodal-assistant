#!/usr/bin/env bash
# Laptop half of the split compute setup (WSL2 Ubuntu). Runs every node except
# the arm controller; the Pi runs the Zenoh router and the arm controller only.
#   bash scripts/laptop_launch.sh <pi-ip> <phone-ip> <gaze-camera-url>
# Order: 1) on the Pi      bash scripts/pi_robot.sh /dev/ttyACM0
#        2) on Windows     python scripts/stream_webcam.py
#        3) here (WSL)     this script, with the Windows host LAN IP as
#                          <gaze-camera-url>, e.g. http://10.71.243.106:8081/video
# Needs NVIDIA_API_KEY for voice; you are prompted for it if it is unset.
set -euo pipefail
PI_IP=${1:?usage: laptop_launch.sh <pi-ip> <phone-ip> <gaze-camera-url>}
PHONE_IP=${2:?usage: laptop_launch.sh <pi-ip> <phone-ip> <gaze-camera-url>}
GAZE_CAMERA_URL=${3:?usage: laptop_launch.sh <pi-ip> <phone-ip> <gaze-camera-url>}
cd "$(dirname "$0")/.."

set +u
. /opt/ros/jazzy/setup.bash
. "$HOME/robot-venv/bin/activate"
. install/setup.bash
set -u
# ROS node scripts use the system python; expose the venv packages to them.
export PYTHONPATH="$VIRTUAL_ENV/lib/python3.12/site-packages:${PYTHONPATH:-}"

# Talk to the Zenoh router on the Pi. No inbound port is needed on the laptop.
export RMW_IMPLEMENTATION=rmw_zenoh_cpp
# "client" mode makes the Pi's router relay our topics to the Pi-side nodes.
export ZENOH_CONFIG_OVERRIDE="mode=\"client\";connect/endpoints=[\"tcp/${PI_IP}:7447\"]"
# 0 waits for the router instead of giving up; -1 would skip the check.
export ZENOH_ROUTER_CHECK_ATTEMPTS=0

if [ -z "${NVIDIA_API_KEY:-}" ]; then
  read -rs -p "NVIDIA_API_KEY (not echoed, not stored): " NVIDIA_API_KEY
  echo
  export NVIDIA_API_KEY
fi

# arm:=false leaves arm_controller_node to the Pi; pick_trigger_node stays here
# and reaches it over /arm/command, /arm/done and /arm/status.
ros2 launch assistant_bringup detect_pick.launch.py \
  mock_mode:=false \
  arm:=false \
  auto_pick:=true \
  enable_gaze:=true \
  workspace_camera_url:="http://${PHONE_IP}:8080/video" \
  voice_stream_url:="http://${PHONE_IP}:8080/audio.wav" \
  gaze_camera_device:="${GAZE_CAMERA_URL}" \
  gaze_camera_backend:=ffmpeg
