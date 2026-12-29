# sim

Our arena and the Waffle Pi in **Gazebo**, for trying `tb3_nav2` without the
robot. It is the scene in which the six-waypoint runs and the videos with and
without the rotation shim were made on 2026-12-28 and 12-29.

`tb3_nav2` runs unchanged: only `bringup` is replaced.

```
sim/
├── sim.launch.py       Gazebo + bridge + robot + fake_bringup.py
├── world.sdf           walls of map/arena_real_1, 21 cm high
├── robot.sdf           Waffle with a LiDAR like the COIN D4
├── bridge.yaml         topics between Gazebo and ROS
├── fake_bringup.py     /scan, /odom and TF like the real robot
└── map/arena_real_1.*  the map that belongs to this world
```

**Use `map/arena_real_1.yaml`, not the default map of `tb3_nav2`.**
`src/nav2/map/my_map2` shows the same arena in another frame (turned by about
92°), so the robot would start in the wrong place.
`nav2waypoints/wp1.yaml` is in the frame of `arena_real_1` too.

## Install

Tested on Ubuntu 24.04 with ROS 2 Lyrical:

| Package | Version |
|---|---|
| `ros-lyrical-ros-gz-sim`, `ros-lyrical-ros-gz-bridge` | 3.0.10 |
| `ros-lyrical-nav2-minimal-tb3-sim` (meshes of the robot) | 1.3.0 |
| `ros-lyrical-navigation2` | 1.5.2 |

```bash
sudo apt install ros-lyrical-ros-gz-sim ros-lyrical-ros-gz-bridge ros-lyrical-nav2-minimal-tb3-sim
cd ~/workspaces/ros_ws
rosdep install --from-paths src/nav2 --ignore-src -y
colcon build --packages-select tb3_nav2
```

## Run

Three terminals on the laptop. Start each one with the block below. It keeps
everything on this computer: **the topics are the same as on the real robot, and
without it Nav2 could drive the real one.** `sim.launch.py` refuses to start
without it, the other two do not check.

```bash
cd ~/workspaces/ros_ws
source /opt/ros/lyrical/setup.bash && source install/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID=80; unset ROS_STATIC_PEERS
```

```bash
# 1. Gazebo and the robot (gui:=true opens the Gazebo window)
ros2 launch sim/sim.launch.py

# 2. Nav2, about 10 s until it is active
ros2 launch tb3_nav2 nav2.launch.py map:=$PWD/sim/map/arena_real_1.yaml

# 3. RViz
rviz2 -d /opt/ros/lyrical/share/nav2_bringup/rviz/nav2_default_view.rviz
```

Send a goal with "Nav2 Goal". No "2D Pose Estimate" is needed: the robot starts
at (0, 0), where `nav2.yaml` starts AMCL.

## How it is put together

```
Gazebo -> /scan_raw (100 Hz), /truth_odom -> fake_bringup.py -> /scan (10 Hz), /odom, TF
/cmd_vel -> fake_bringup.py (steps of 0.01, like drive.cpp) -> /cmd_vel_robot -> Gazebo
```

- **No `use_sim_time`.** `fake_bringup.py` stamps everything with the wall
  clock, as on the robot. If Gazebo cannot keep up with real time, the drive is
  not comparable.
- `/truth_odom` is the true pose, for measuring. Nav2 does not use it.
- TF: `odom -> base_footprint -> base_link -> base_scan`. There is no robot model
  in RViz, because `robot_state_publisher` belongs to `bringup`.

## Different from the real robot

- **Odometry errors are drawn once per start** and are always the same: about
  1 % on turns, 0-10 % too much distance. The tests drew new ones after every
  goal. Change the number in `default_rng(1)` for others.
- **The folded arm is only in the scan** (blocked beams and points at 6.5 cm).
  The model has no arm, and stray points behind the arm are not simulated.
- **No boxes and no people.** The tests drew them into the scan with their own
  tool, that is not part of this folder. No glossy walls, no Wi-Fi either.
- Walls are 1 cm thick and stand in the middle of the map cells. Walls that
  filled the cells moved AMCL by about 4 cm.

## Checked

2026-12-29, laptop, with the files in this folder and `tb3_nav2` as it is:

| Drive | Reached | Time |
|---|---|---|
| Six-waypoint route, one goal at a time | 6 of 6 | 6-24 s per goal |
| `nav2waypoints/wp1.yaml` with "Waypoint Following", first run | 7 of 7 | 162 s |
| The same, second run with `gui:=true` | 7 of 7 | 125 s |

The robot stopped 9-12 cm from the goals (true pose). Waypoint 5 is the tight one:
at y = 1.258 it is 17 cm from a wall, and below about 15.5 cm the planner finds no
path. In the first run the robot needed 48 s and one recovery turn to get out of it,
in the second 19 s.

## License

`world.sdf` and `robot.sdf` are made from `tb3_sandbox.sdf.xacro` and
`gz_waffle.sdf.xacro` of
[nav2_minimal_turtlebot_simulation](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation)
(Apache-2.0). What was changed is written at the top of each file. The meshes are
not copied, they come from the installed package.
