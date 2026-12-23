#!/usr/bin/env bash
# Removes what install_native.sh installed. apt shows the list and asks before removing anything.
# Packages you had installed yourself before (e.g. your own ROS install) are kept.
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$HERE")"
STATE=/var/lib/cleanbot-sim

if dpkg -s cleanbot-sim-deps >/dev/null 2>&1; then
  sudo apt-get -o DPkg::Lock::Timeout=900 purge cleanbot-sim-deps
  sudo apt-get -o DPkg::Lock::Timeout=900 autoremove --purge          # removes the ROS/Gazebo packages pulled in by it
else
  echo "cleanbot-sim-deps is not installed"
fi
if [ -f "$STATE/added-equivs" ]; then sudo apt-get -o DPkg::Lock::Timeout=900 purge -y equivs && sudo apt-get -o DPkg::Lock::Timeout=900 autoremove --purge -y; fi
if [ -f "$STATE/added-ros-repo" ]; then
  sudo apt-get -o DPkg::Lock::Timeout=900 purge -y ros2-apt-source
  sudo apt-get -o DPkg::Lock::Timeout=900 update
fi
sudo rm -rf "$STATE"
read -rp "Also delete the workspace build output (build/ install/ log/ in $REPO)? [y/N] " a
[[ "$a" =~ ^[Yy]$ ]] && rm -rf "$REPO/build" "$REPO/install" "$REPO/log"
echo "Removed."
