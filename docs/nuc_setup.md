# Intel NUC setup

Target: Ubuntu 22.04 + ROS 2 Humble desktop. Two ways:

* copy the whole project folder to the NUC and run `bash scripts/setup_nuc.sh`, or
* do the same steps by hand (they are listed below in the same order).

The project must be on a Linux file system on the NUC (e.g. `~/SchoolRobotCompePrac2`),
not on an NTFS/exFAT stick: colcon needs symlinks and executable bits.

## 0. ROS 2 Humble

If not installed yet (<https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html>):

```bash
sudo apt install ros-humble-desktop ros-dev-tools
```

Check: `ls /opt/ros/humble/setup.bash`.

## 1. Transfer the project

From the development machine:

```bash
NUC_HOST=<user>@<nuc-ip> bash scripts/sync_to_nuc.sh          # rsync over SSH
NUC_HOST=<user>@<nuc-ip> bash scripts/sync_to_nuc.sh --build  # and build there
```

or copy the folder with a USB stick (ext4 formatted) / `scp -r`.

## 2. Provision (one command)

```bash
cd ~/SchoolRobotCompePrac2
bash scripts/setup_nuc.sh --net-iface <ethernet-interface>    # e.g. eno1 (see `ip link`)
```

It is idempotent and does:

1. **apt**: `navigation2`, `nav2_bringup`, `slam_toolbox`, `pointcloud_to_laserscan`,
   `teleop_twist_keyboard`, `twist_mux`, `rviz2`, `pcl_ros`, `pcl_conversions`,
   `python3-serial`, `python3-numpy`, `python3-yaml`, build tools.
2. **Livox-SDK2** — skipped when a shared library is already in `/usr/local/lib`
   (`liblivox_sdk_shared.so` or the newer `liblivox_lidar_sdk_shared.so`).
3. **livox_ros_driver2** — skipped when the package is already available (an existing
   workspace sourced from `~/.bashrc`, as on `columbina` with `~/mid360_ws`); otherwise built
   from source (`./build.sh humble`) into `~/omnicar_deps/ws_livox`.
4. **Serial access**: user in `dialout`, udev rule `udev/99-omnicar.rules` → `/dev/omnicar`,
   ModemManager disabled (it would probe the port with AT commands and hold it for ~30 s).
5. **Network** for the Mid-360: static `192.168.1.50/24` on the given interface — skipped when
   some interface already has that address (`ip addr`).
6. **Environment file** `~/.omnicar_env.sh` (sourced from `~/.bashrc`): ROS, the livox
   workspace, this workspace, `LD_LIBRARY_PATH`, `ROS_DOMAIN_ID=42`, `ROS_LOCALHOST_ONLY=1`.
   Set `ROS_LOCALHOST_ONLY=0` before sourcing if RViz should run on another computer.
7. **Build**: `colcon build --symlink-install` in `ros2_ws/`.

## 3. Lidar IP

Edit `ros2_ws/src/omnicar_bringup/config/livox/MID360_config.json`: set `"ip"` under
`lidar_configs` to the address printed on the lidar's label (Mid-360 default
`192.168.1.1xx`; reference car: `192.168.1.173`), keep the host at `192.168.1.50`. Then `colcon build --symlink-install`
once more (config files are installed by copy/symlink).

## 4. Checks

```bash
source ~/.omnicar_env.sh
ls -l /dev/omnicar                     # -> /dev/ttyACM?  (board connected, powered)
ls /usr/local/lib | grep livox          # liblivox_sdk_shared.so or liblivox_lidar_sdk_shared.so
ros2 pkg prefix livox_ros_driver2       # /home/<user>/omnicar_deps/ws_livox/install/livox_ros_driver2
ros2 pkg executables omnicar_base       # base_controller, fake_mcu, odom_check, serial_bridge
ping -c 3 192.168.1.173                 # the lidar (your lidar's IP)
ros2 topic hz /livox/lidar              # after launching robot.launch.py: ~10 Hz
```

## Troubleshooting

| symptom | cause / fix |
|---------|-------------|
| `/dev/ttyACM0` exists but `/dev/omnicar` does not | the serial string does not match (other firmware?) or the rule is not loaded: `sudo udevadm control --reload-rules && sudo udevadm trigger`; show the serial with `udevadm info /dev/ttyACM0`. |
| `serial_bridge` cannot open the port ("Device or resource busy") | another process (ModemManager, a terminal, `ros2 run ... ` twice) holds it: `sudo lsof /dev/omnicar`, `sudo systemctl stop ModemManager`. |
| no `/livox/lidar` | host IP not `192.168.1.50`, lidar IP wrong in the JSON, cable/link down (`ip addr`), or `ldd` of the driver misses `/usr/local/lib` (`source ~/.omnicar_env.sh`). |
| `liblivox_sdk_shared.so: cannot open shared object file` | `export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:/usr/local/lib` (the env file does this). |
| colcon: "The current directory is not part of a colcon workspace" | run `colcon build` inside `ros2_ws/` (the folder with `src/`). |
| RViz on another PC sees nothing | `ROS_LOCALHOST_ONLY` must be 0 on both and `ROS_DOMAIN_ID` identical. |
