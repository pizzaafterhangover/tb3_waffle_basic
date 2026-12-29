# tb3_waffle_basic

Personal repository: a ROS 2 Lyrical workspace that runs **Cartographer (mapping) and
Nav2 (navigation) on the Raspberry Pi** of a TurtleBot3 Waffle Pi with OpenManipulator-X.
The laptop only runs RViz.

## Real drives

Nav2 on the real robot on 2026-12-29: the 7 waypoints of `nav2waypoints/wp1.yaml`
with RViz "Waypoint Following", map `sim/map/arena_real_1`, 8× speed. Drawn from the
recorded bags: map, path driven (blue), current global path (white), filtered LiDAR
(red), footprint (yellow), goals (green, filled when reached). Positions are what AMCL
estimated, not measured from outside.

| real5: 7 of 7, about 168 s | real6: 7 of 7 with three boxes, about 183 s |
|---|---|
| ![real5](docs/real5.gif) | ![real6](docs/real6.gif) |

In real6 the way from 3 to 4 was blocked, so the robot went round (7.5 m); on the way
from 6 to 7 a box was taken away and about 1.7 s later the path changed from 7.1 m to
3.3 m. Full-size videos: `docs/real5.mp4`, `docs/real6.mp4`. Details: `test/README.md`.

## Hardware

| Part | What |
|---|---|
| Robot computer | **Raspberry Pi 4 Model B Rev 1.5**, 4 GB RAM (3.7 GiB usable) |
| CPU | Broadcom BCM2711, 4 × Cortex-A72 at 1.8 GHz, aarch64 |
| Storage | 64 GB SanDisk USB 3.2 Gen1 drive, 57.3 GiB (boots from it, `/dev/sda`) |
| Robot OS | Ubuntu 26.04.1 LTS, kernel 7.0.0-1024-raspi |
| Board | OpenCR on `/dev/ttyACM0` (Dynamixel Protocol 2.0, ID 200, 1 Mbps) |
| LiDAR | COIN D4 (LDS-03) |
| Arm | OpenManipulator-X (4 joints + gripper) |
| Laptop | Ubuntu 24.04.5 LTS, x86_64: RViz only |

Measured on the Pi (2026-12-29): Nav2 driving on the real robot used 39–40 % of the
whole Pi on average, 45–46 % at most.

## Packages in this repository

| Path | Package | Version | What it does |
|---|---|---|---|
| `src/bringup` | `bringup` | 0.1.0 | our `drive` node (OpenCR: wheels, arm, odometry) and `teleop`, URDF, launch |
| `src/coin_d4_driver` | `coin_d4_driver` | 1.0.2 | ROBOTIS COIN D4 LiDAR driver |
| `src/cartographer` | `tb3_cartographer` | 0.1.0 | Cartographer settings and launch for this robot |
| `src/nav2` | `tb3_nav2` | 0.1.0 | Nav2: AMCL, NavFn A*, MPPI behind a rotation shim |
| `patches/` | | | changes Cartographer needs to build and run on Ubuntu 26.04 |
| `maps/` | | | saved maps |
| `nav2waypoints/` | | | waypoints for checking Nav2 (frame of `sim/map/arena_real_1`) |
| `sim/` | | | the arena and robot in Gazebo, to try `tb3_nav2` without the robot |
| `test/` | | | how Nav2 was tested and the results (real robot and Gazebo) |
| `docs/` | | | videos of the real drives |
| `tools/` | | | scripts used to tune Cartographer and Nav2 (see `tools/README.md`) |

## Versions used

Robot (Pi) packages, as installed on 2026-12-29. The laptop has the same ROS 2 but
Nav2 1.5.2 and RViz 15.2.6 (Ubuntu 24.04 builds).

| What | Package | Version |
|---|---|---|
| ROS 2 | `ros-lyrical-ros-base` | Lyrical Luth, 0.13.0 |
| Client library | `ros-lyrical-rclcpp` | 32.0.4 |
| DDS | `ros-lyrical-rmw-fastrtps-cpp` | 9.4.11 |
| Nav2 | `ros-lyrical-navigation2` and the `nav2_*` packages below | 1.5.3 |
| | `nav2_amcl`, `nav2_map_server`, `nav2_planner`, `nav2_navfn_planner` | 1.5.3 |
| | `nav2_controller`, `nav2_mppi_controller`, `nav2_rotation_shim_controller` | 1.5.3 |
| | `nav2_bt_navigator`, `nav2_behaviors`, `nav2_waypoint_follower` | 1.5.3 |
| | `nav2_velocity_smoother`, `nav2_collision_monitor`, `nav2_lifecycle_manager` | 1.5.3 |
| Cartographer | `cartographer`, built from source: github.com/ros2/cartographer, branch `ros2`, commit `1489fc9` + `patches/cartographer.patch` | 2.0.9004 |
| | `cartographer_ros`, built from source: github.com/ros2/cartographer_ros, branch `ros2`, commit `7433452` + `patches/cartographer_ros.patch` | 2.0.9003 |
| | `ros-lyrical-cartographer-ros-msgs` (apt) | 2.0.9003 |
| LiDAR filter | `ros-lyrical-laser-filters` | 2.3.2 |
| OpenCR | `ros-lyrical-dynamixel-sdk` | 4.1.0 |
| Robot model | `ros-lyrical-robot-state-publisher` | 3.5.6 |
| TF | `ros-lyrical-tf2-ros` | 0.45.10 |
| Launch | `ros-lyrical-launch-ros` | 0.29.10 |
| Messages | `geometry_msgs`, `nav_msgs`, `sensor_msgs` | 5.9.4 |
| Build | `ros-lyrical-ament-cmake`, `ament-cmake-gtest` | 2.8.9 |
| | `python3-colcon-common-extensions` | 0.3.0 |
| | `python3-rosdep` | 0.27.0 |
| System libraries | `libabsl-dev` | 20260107.0 |
| (Cartographer) | `libceres-dev` 2.2.0, `libprotobuf-dev` 3.21.12, `libgoogle-glog-dev` 0.6.0, `libgflags-dev` 2.2.2, `liblua5.2-dev` 5.2.4, `libcairo2-dev` 1.18.4, `libboost-iostreams-dev` 1.90.0 | |
| Laptop | `ros-lyrical-rviz2` 15.2.6, `ros-lyrical-nav2-bringup` 1.5.2 (for its RViz layout) | |

Only `cartographer_ros_msgs` has an apt package for Lyrical on the Pi (checked 2026-12-29);
`cartographer` and `cartographer_ros` are built from source in their own workspace (step 2).

## From clone to driving

### 1. Clone and install dependencies (Pi)

```bash
mkdir -p ~/workspaces && cd ~/workspaces
git clone git@github.com:pizzaafterhangover/tb3_waffle_basic.git ros_ws
cd ros_ws
source /opt/ros/lyrical/setup.bash
sudo apt install ros-lyrical-navigation2 ros-lyrical-laser-filters ros-lyrical-dynamixel-sdk \
                 ros-lyrical-cartographer-ros-msgs
rosdep install --from-paths src --ignore-src -y --skip-keys cartographer_ros
sudo usermod -aG dialout $USER     # OpenCR serial port; log out and back in
```

The docs and waypoints assume the path `~/workspaces/ros_ws`.

### 2. Build Cartographer from source (Pi, once)

```bash
mkdir -p ~/carto_ws/src && cd ~/carto_ws/src
git clone -b ros2 https://github.com/ros2/cartographer.git
git clone -b ros2 https://github.com/ros2/cartographer_ros.git
git -C cartographer checkout 1489fc9
git -C cartographer_ros checkout 7433452
git -C cartographer apply ~/workspaces/ros_ws/patches/cartographer.patch
git -C cartographer_ros apply ~/workspaces/ros_ws/patches/cartographer_ros.patch
touch cartographer_ros/cartographer_ros_msgs/COLCON_IGNORE   # apt package used instead
touch cartographer_ros/cartographer_rviz/COLCON_IGNORE       # no RViz on the Pi
cd ~/carto_ws
rosdep install --from-paths src --ignore-src -y
MAKEFLAGS=-j2 colcon build --executor sequential \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF
```

`-j2` and one package at a time keep the build within the Pi's 4 GB (the settings it was built with).
What the patches fix:

- `cartographer.patch`: newer abseil (Ubuntu 26.04) removed the unprefixed
  thread-safety macros (`GUARDED_BY` …); adds `absl_compat.h` and force-includes it.
- `cartographer_ros.patch`: `node_main` and `assets_writer_main` defined gflags that the
  shared library already defines, and the node aborted with "flag defined more than once".

`tb3_cartographer` also preloads `libabsl_deadlock_off.so` into both Cartographer
nodes: abseil's deadlock check killed `cartographer_node` after about 30 s on the Pi
(see `src/cartographer/src/absl_deadlock_off.cpp`).

### 3. Build this workspace (Pi)

```bash
source ~/carto_ws/install/setup.bash
cd ~/workspaces/ros_ws
colcon build --symlink-install
```

### 4. Network settings (Pi and laptop)

The Wi-Fi drops multicast, so each machine names the other one. Put these in
`~/.bashrc` on both, with the same domain number:

```bash
source /opt/ros/lyrical/setup.bash
source ~/carto_ws/install/setup.bash            # Pi only
source ~/workspaces/ros_ws/install/setup.bash   # Pi only
export ROS_DOMAIN_ID=<same number on both>
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_STATIC_PEERS=<the other machine's IP>
```

Use IPs, not `.local` names: mDNS was unreliable here. With the peer set on one side
only, some nodes are missing.

### 5. Start the robot (Pi)

```bash
ros2 launch bringup bringup.launch.py
```

Clear the space around the arm: it moves from folded to home for about 7 s.
Ctrl+C folds it again before the torque goes off. Driving by keyboard and the
`drive` node's parameters: `src/bringup/README.md`.

### 6a. Make a map (Pi + laptop)

```bash
# Pi, with bringup running
ros2 launch tb3_cartographer cartographer.launch.py
# laptop
rviz2 -d <clone>/src/cartographer/rviz/cartographer.rviz
# drive around with teleop, then save on the Pi
ros2 run nav2_map_server map_saver_cli -f ~/workspaces/ros_ws/maps/<name>
```

### 6b. Navigate on a map (Pi + laptop)

```bash
# Pi, with bringup running (default map: src/nav2/map/my_map2.yaml)
ros2 launch tb3_nav2 nav2.launch.py map:=/absolute/path/to/map.yaml
# laptop
ros2 run rviz2 rviz2 -d /opt/ros/lyrical/share/nav2_bringup/rviz/nav2_default_view.rviz
```

Set "2D Pose Estimate" if the robot did not start where the map was started, then send
a "Nav2 Goal". For `nav2waypoints/wp1.yaml` start Nav2 with
`map:=$HOME/workspaces/ros_ws/sim/map/arena_real_1.yaml`: the waypoints are in that map's
frame (the same arena as `my_map2`, turned by about 92°).
Settings, results and history: `src/nav2/README.md`.
