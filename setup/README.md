# Setting up a machine for the simulation showcase

Two ways, both removable in one command. Ubuntu 22.04 is required (Jetson AGX Orin: JetPack 6).

## A. Native install (recommended on the Orin: simplest GPU access)

```bash
cd setup
./install_native.sh          # adds the ROS 2 apt repo if missing, installs packages.txt, builds the workspace
source /opt/ros/humble/setup.bash && source ../install/setup.bash
ros2 launch cleaning_robot_showcase showcase.launch.py
```
Everything is installed through one local meta-package, `cleanbot-sim-deps`. To remove it all:
```bash
./uninstall_native.sh        # apt purge cleanbot-sim-deps + autoremove; removes the ROS repo only if the installer added it
```
apt lists what it will remove and asks first. Packages you installed yourself before are kept.

## B. Docker (nothing installed on the host but one image)

```bash
cd setup/docker
./build.sh                                       # once, ~3 GB image "cleanbot-sim"
./run.sh                                         # shell inside; first time:
colcon build --symlink-install --packages-up-to cleaning_robot_showcase && source install/setup.bash
ros2 launch cleaning_robot_showcase showcase.launch.py
./remove.sh                                      # deletes the image (and optionally the build output)
```
On the Orin, `run.sh` adds `--runtime nvidia` automatically. Check the GPU is used with
`glxinfo -B | grep renderer` inside the container: it should name NVIDIA / Tegra, not llvmpipe.

## Jetson tips
- `sudo nvpmodel -m 0 && sudo jetson_clocks` for full performance.
- Watching from a laptop: launch with `rviz:=false` on the Orin, run RViz on the laptop with the same `ROS_DOMAIN_ID`
  and network (`rviz2 -d src/cleaning_robot_showcase/rviz/showcase.rviz`).
- If `ign gazebo` is missing after install, add the Gazebo repo and `sudo apt install ignition-fortress`
  (https://gazebosim.org/docs/fortress/install_ubuntu).
