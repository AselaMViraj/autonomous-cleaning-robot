#!/usr/bin/env bash
# Installs everything for the simulation showcase directly on Ubuntu 22.04 (Jetson: JetPack 6).
#
# All packages are pulled in through ONE local meta-package, "cleanbot-sim-deps", so they can be
# removed again with ./uninstall_native.sh (apt removes only what this install brought in;
# anything you had installed yourself before stays).
#
#   ./install_native.sh            # install deps + build the workspace
#   ./install_native.sh --no-build # deps only
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
REPO="$(dirname "$HERE")"
STATE=/var/lib/cleanbot-sim
. /etc/os-release
[ "${VERSION_CODENAME}" = "jammy" ] || { echo "Needs Ubuntu 22.04 (jammy); this is ${PRETTY_NAME}. On Jetson use JetPack 6."; exit 1; }

sudo mkdir -p "$STATE"

# 1. ROS 2 apt repository (remember whether we added it, so uninstall only removes our own)
if ! grep -rqs "packages.ros.org/ros2/ubuntu" /etc/apt/sources.list /etc/apt/sources.list.d/; then
  echo ">> adding the ROS 2 apt repository (official ros2-apt-source package)"
  sudo apt-get -o DPkg::Lock::Timeout=900 update
  sudo apt-get -o DPkg::Lock::Timeout=900 install -y curl
  V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F '"tag_name"' | awk -F'"' '{print $4}')
  curl -L -o /tmp/ros2-apt-source.deb \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${V}/ros2-apt-source_${V}.jammy_all.deb"
  sudo dpkg -i /tmp/ros2-apt-source.deb && rm -f /tmp/ros2-apt-source.deb
  sudo touch "$STATE/added-ros-repo"
fi
sudo apt-get -o DPkg::Lock::Timeout=900 update
dpkg -s equivs >/dev/null 2>&1 || { sudo apt-get -o DPkg::Lock::Timeout=900 install -y equivs; sudo touch "$STATE/added-equivs"; }

# 2. one meta-package that depends on everything in packages.txt
DEPS=$(grep -vE '^\s*(#|$)' "$HERE/packages.txt" | paste -sd, - | sed 's/,/, /g')
TMP=$(mktemp -d)
cat > "$TMP/cleanbot-sim-deps" <<CTL
Section: misc
Priority: optional
Package: cleanbot-sim-deps
Version: 1.0
Maintainer: cleaning robot showcase <noreply@localhost>
Depends: ${DEPS}
Description: dependencies of the cleaning robot simulation showcase
 Remove with: sudo apt purge cleanbot-sim-deps && sudo apt autoremove --purge
CTL
(cd "$TMP" && equivs-build cleanbot-sim-deps >/dev/null)
echo ">> installing (about 2-3 GB)"
sudo apt-get -o DPkg::Lock::Timeout=900 install -y "$TMP"/cleanbot-sim-deps_1.0_all.deb
rm -rf "$TMP"

# 3. Gazebo check
set +u; source /opt/ros/humble/setup.bash; set -u   # ROS setup scripts use unset variables
ign gazebo --versions >/dev/null 2>&1 && echo ">> Gazebo $(ign gazebo --versions | head -1) OK" \
  || echo "!! 'ign gazebo' not found - see README (setup section) for the Fortress fallback"
echo ">> OpenGL renderer: $(glxinfo -B 2>/dev/null | grep -i 'renderer string' | cut -d: -f2 || echo 'no display')"

# 4. build only what the showcase needs (skips the real-hardware drivers)
if [ "${1:-}" != "--no-build" ]; then
  cd "$REPO"
  [ -d src/cleaning_robot_showcase ] || { echo "!! $REPO is not the repo root (no src/cleaning_robot_showcase). Put setup/ inside the repo, or build there yourself."; exit 1; }
  colcon build --symlink-install --packages-up-to cleaning_robot_showcase
  echo
  echo "Done. In each new terminal:  source /opt/ros/humble/setup.bash && source $REPO/install/setup.bash"
  echo "Run:                         ros2 launch cleaning_robot_showcase showcase.launch.py"
fi
