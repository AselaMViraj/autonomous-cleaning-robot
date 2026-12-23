# Troubleshooting

| Symptom | Cause and fix |
|---|---|
| `ros2: command not found`, or `No module named 'rclpy'` | ROS isn't loaded in that terminal. Run `source /opt/ros/humble/setup.bash` (add it to `~/.bashrc`). If you built without it loaded, run the build again after sourcing. |
| Gazebo crashes on WSL with `GL3PlusTextureGpu::copyTo ... UnimplementedException` | Run `export LIBGL_ALWAYS_SOFTWARE=1`. If it still crashes, also run `export CLEANBOT_RENDER_ENGINE=ogre`. |
| The Gazebo window doesn't open | `CLEANBOT_HEADLESS=1` is set. Run `unset CLEANBOT_HEADLESS`, or open a new terminal after removing it from `~/.bashrc` (re-sourcing doesn't unset it). |
| Gazebo starts, then "process has finished cleanly" and the launch stops | On WSL: `LIBGL_ALWAYS_SOFTWARE` / `IGN_IP` are missing. |
| `ign service -l` lists nothing, or the camera tools don't work | Gazebo and your terminal picked different network interfaces. Set `export IGN_IP=127.0.0.1` everywhere, then restart the simulation. |
| "nodes share an exact name", RTPS / shared-memory errors, "jump back in time" | Processes left over from an earlier run. Run `pkill -f ros2; pkill -f ign; ros2 daemon stop; rm -f /dev/shm/fastrtps_*`. |
| RViz "No transform from ... to map" in the first seconds | Normal while SLAM starts. Press **Reset** in RViz if it stays. |
| The mission waits at "Waiting for Nav2 and SLAM" | The mission retries Nav2's state check with timeouts. If it really hangs, check `ros2 lifecycle get /controller_server`. |
| Very slow simulation | Check the real-time factor (RTF) at the bottom of Gazebo. On a Jetson run `sudo nvpmodel -m 0 && sudo jetson_clocks`. Without a GPU, use `CLEANBOT_LITE=1` and `CLEANBOT_HEADLESS=1`. Timeouts use simulation time, so a slow run still finishes. |
| Jetson boot hangs at "A start job is running for Snap Daemon / Docker" | Usually a nearly full eMMC. Check `df -h /` and keep 10 GB free. `sudo systemctl disable snapd.seeded.service` stops the boot from waiting on snap. |
| Ubuntu crash-report pop-ups while recording | Run `sudo rm -f /var/crash/*` and `sudo systemctl disable --now apport`, then set `enabled=0` in `/etc/default/apport`. |
| Mission logs | Node output goes to `~/.ros/log/python3_<pid>_*.log`. Easier: `ros2 launch ... 2>&1 \| tee ~/run.txt`, then `grep -E "surface at\|furniture at\|Table at\|no progress" ~/run.txt`. |

**About `setup/uninstall_native.sh`:** it runs `apt autoremove`. On a machine with other hand-installed
drivers (cameras, for example), use `sudo apt purge cleanbot-sim-deps`, then `sudo apt autoremove --dry-run`,
and read the list before removing anything.
