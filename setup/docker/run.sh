#!/usr/bin/env bash
# Opens a shell in the container with the repo mounted at /ws, the GPU and the display.
#   ./run.sh                       # shell; first time: colcon build --symlink-install --packages-up-to cleaning_robot_showcase
#   ./run.sh ros2 launch cleaning_robot_showcase showcase.launch.py
# Build output (build/ install/ log/) lands in the repo folder, so it survives container restarts.
set -euo pipefail
REPO="$(cd "$(dirname "$0")/../.." && pwd)"
GPU=()
if docker info 2>/dev/null | grep -q 'Runtimes:.*nvidia'; then GPU=(--runtime nvidia); fi
xhost +local:root >/dev/null 2>&1 || echo "(no X display: GUIs won't open - use rviz:=false and RViz on another PC)"
CMD=("$@"); [ ${#CMD[@]} -eq 0 ] && CMD=(bash)
docker run -it --rm --name cleanbot-sim "${GPU[@]}" \
  --network host --ipc host \
  -e DISPLAY="${DISPLAY:-:0}" -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}" -e QT_X11_NO_MITSHM=1 \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$REPO":/ws \
  cleanbot-sim bash -ic "${CMD[*]}"
