# tb3_nav2

Nav2 for our TurtleBot3 Waffle Pi with OpenManipulator-X, on a saved map, on
**ROS 2 Lyrical**. AMCL localizes, NavFn (A*) plans, and MPPI behind a rotation
shim follows the path. Nav2 runs **on the robot (Pi)**; the laptop only runs RViz.

Final values: tuned in Gazebo and load-tested on the Pi on 2026-12-28
(`~/workspaces/waffle_mpx/nav_bench/mppi`, report `MPPI_보고서.pdf`), then
adjusted on the real robot on 2026-12-29: two drives reached 7 of 7 test
waypoints, one with three boxes in the way. Not yet checked on the real robot:
the footprint after a fresh Nav2 start (it was set with `param set` in those
drives), something crossing in front of the robot, and the back-up step of the
recovery (only the turns were used). PC and Pi
`src/nav2` were identical on 2026-12-29.

```
nav2/
├── launch/nav2.launch.py   scan filter + Nav2 servers + lifecycle_manager_nav2
├── config/nav2.yaml        all parameters
├── config/navigate.xml     behavior tree (10 Hz replanning)
└── map/my_map2.*           default map (the arena in another frame than sim/map/arena_real_1)
```

## Run

```bash
# Pi, after bringup is up
ros2 launch tb3_nav2 nav2.launch.py            # map:=/abs/path/other.yaml for another map

# Laptop (nav2_bringup's rviz_launch.py runs in the /navigation namespace and shows nothing)
ros2 run rviz2 rviz2 -d /opt/ros/lyrical/share/nav2_bringup/rviz/nav2_default_view.rviz
```

The Wi-Fi drops multicast, so both machines need `ROS_STATIC_PEERS` set to the
other one's IP. With it set on one side only, some nodes are missing. Use IPs,
not `pa28pi.local`: mDNS is unreliable here, and the Pi's DHCP address changes
(10.2.170.73 on 12-28, 10.2.170.71 on 12-29).

## Test waypoints

`~/workspaces/ros_ws/nav2waypoints/wp1.yaml` holds 7 waypoints made to check
Nav2. **They are in the frame of `sim/map/arena_real_1.yaml`**, the map the real
drives of 2026-12-29 used, so start Nav2 with
`map:=$HOME/workspaces/ros_ws/sim/map/arena_real_1.yaml`. The default `my_map2`
shows the same arena turned by about 92°: there one of the points lies 7 cm from a wall.
Load them in RViz's Nav2 panel (Waypoint / Nav Through Poses mode, "Load WPs") and
start "Waypoint Following". Results: `test/README.md`.

## How it is put together

```
/scan -> laser_filters -> /scan_filtered -> amcl, costmaps, collision_monitor
bt_navigator (navigate.xml) -> planner_server (NavFn A*) every 0.1 s
                            -> controller_server (RotationShim -> MPPI)
   -> cmd_vel_nav -> velocity_smoother -> collision_monitor -> /cmd_vel -> bringup drive
behavior_server (spin, backup, ...) -> cmd_vel_nav (same chain)
waypoint_follower: RViz "Waypoint Following"
lifecycle_manager_nav2: starts them 5 s after launch (the RViz Nav2 panel looks for this name)
```

## Final values that matter

| What | Value | Why |
|---|---|---|
| Scan filter | drop 138–204° (behind the folded arm), drop < 0.12 m | beams slipping through the arm left points that could never be cleared |
| Controller | RotationShim (turn above 1.0 rad off, hand over below 0.3, 1.0 rad/s), then MPPI | turns in place at the start and at the goal heading |
| MPPI horizon | 30 × 0.1 s = 3 s, control 10 Hz | 2 s made standing still the best answer; 10 Hz halves the Pi load |
| Speeds | vx 0.26 / -0.1 m/s, wz 1.0 rad/s | may back out slowly |
| Path critics | thresholds scaled down from the 0.5 m/s defaults | with defaults they never switched on and the robot cut corners |
| CostCritic | weight 6, near_collision_cost 254, near_goal_distance 0.4 | keeps off walls without stopping before narrow goals |
| Goal checker | xy 0.06 m + 0.05 buffer, yaw 0.065 rad | AMCL moves 3–5 cm while turning on the spot |
| Footprint | front corners cut, padding 0.03 m | with a box + 0.1 m padding no path existed beside a wall |
| Costmaps | global 5 cm, inflation scale 5.0; local 2.5 cm, scale 3.0 | 5 cm local cells blocked turning in narrow slots |
| Behavior tree | replan 10 Hz, none within 25 cm of the goal | a new path at the goal made the robot swing between turning and creeping |
| Recovery | 9 tries; each one: spin +90° / spin -90° / back up 10 cm in turn, then AMCL update, clear global costmap | the shim only turns the short way; the lidar cannot see behind the arm |

Pi load in Gazebo (2026-12-28): whole Pi 28 % average, 31 % max,
controller_server about 20 % of one core, no missed control cycles.
On the real robot (2026-12-29): whole Pi 39–40 % average, 45–46 % max,
controller_server about 24 % of one core, no missed control cycles.

## History (backups on PC and Pi removed 2026-12-29, summarized here)

- **Before 12-24** (`.backup-20261224`): RPP controller, A*, AMCL `likelihood_field`,
  updates every 0.25 m / 0.2 rad. The arm was cut out in `coin_d4_driver`
  (`min_range` 0.12); `cartographer.lua` tracked `base_footprint`.
- **12-24**: arm filtering moved from the driver to `laser_filters` (`/scan_filtered`,
  driver back to `min_range` 0.05). AMCL `likelihood_field_prob`, updates every 0.1 m / 0.1 rad.
  Cartographer `tracking_frame` set to `imu_link` with the tested settings.
- **12-28 16:20** (`-dwb`): DWB controller at 20 Hz, Dijkstra.
- **12-28 17:15** (`-bt`): MPPI replaced DWB; A* back on; planner 10 Hz; the
  wait-and-retry tree replaced by the 10 Hz replanning tree. behavior_server and
  waypoint_follower added; lifecycle manager renamed to `lifecycle_manager_nav2`.
- **12-28 18:40** (`-mppi`): Gazebo tuning (W3): 3 s horizon, rotation shim,
  1.0 rad/s, CostCritic values, goal tolerance, local costmap 2.5 cm, rear scan filter.
- **Pi copy before the 12-28 deploy** (`~/workspaces/ros_ws_backup_20261228` on the Pi):
  MPPI at 20 Hz with Nav2's default critic thresholds, A*; bringup without arm support.
- **12-29 09:25** (`-forward`): no new path within 25 cm of the goal.
- **12-29 10:32** (`-backonly`): `vx_min` 0 → -0.1, recovery backs up 5 cm every third try.
- **12-29 10:53** (`-boxfootprint`): recovery turns ±90° or backs up in turn,
  25 → 9 tries; global inflation scale 3.0 → 5.0.
- **12-29 11:06**: footprint with cut front corners, padding 0.1 → 0.03.
- **12-29 16:20**: recovery backs up 10 cm instead of 5 cm (5 cm was hard to see on the robot).

The arm backup (`.backup-20261228-arm`) is summarized at the end of `src/bringup/README.md`.
