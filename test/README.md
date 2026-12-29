# test

How `tb3_nav2` was tested, and what came out. The final settings are in
`src/nav2/config/`; their reasons are in `src/nav2/README.md`.

**All goals below are in the frame of `sim/map/arena_real_1.yaml`, not
`src/nav2/map/my_map2.yaml`.** Both maps show the same arena, but `my_map2` is
turned by about 92°: there one point of `wp1.yaml` lies 7 cm from a wall.

## Goal lists

| List | Where | What |
|---|---|---|
| `nav2waypoints/wp1.yaml` | this repo | 7 waypoints for checking Nav2, used on the real robot on 2026-12-29 and in `sim/`. Waypoint 5 (`waypoint4`) has y = 1.2576 (the same as waypoint 1): at 1.30 it is 13 cm from a wall and the planner finds no path |
| Six-waypoint route | `my_route_36.yaml` / `SIX` in the bench | the six places of a real drive on 2026-12-24 that stopped at the 4th; a different list from `wp1.yaml`, same map frame |
| Narrow slot, 9-goal loop, return to start | the bench (`lab.py`) | Gazebo courses: in and out of the slot where the robot once got stuck; nine goals with a box and a person crossing; driving back to the start |

## Real robot, 2026-12-29

Map `arena_real_1`, 0.26 m/s, RViz "Waypoint Following" with the 7 places of
`wp1.yaml`. Footprint and padding were set with `ros2 param set` during these drives,
to the same values that are now in `nav2.yaml`.

| Drive | Settings | Result |
|---|---|---|
| real3, 10:34 | before the last changes, waypoint 5 at y = 1.30 | 7 of 8 goals. Waypoint 5 is 13 cm from a wall: no path at all, failed after 100 s |
| real5, 10:55 | final, waypoint 5 at y = 1.250 | **7 of 7**, about 168 s. Slowest leg 5 → 6 (39 s), with a recovery turn |
| real6, 11:00 | final, waypoint 5 at y = 1.256, **three boxes** | **7 of 7**, about 183 s. Leg 3 → 4 was blocked, detour of 7.5 m. On leg 6 → 7 a box was taken away; about 1.7 s later the path changed from 7.1 m to 3.3 m |

Pi load during these drives: whole Pi 39–40 % on average, 45–46 % at most,
controller_server about 24 % of one core, no missed control cycles.

Limits: one lap per setting. Some places measured 1–4 cm to a wall (with the
footprint taken as a box, so on the safe side). Something crossing in front of
the robot was not tried on the real robot, and neither was a fresh Nav2 start with
the footprint from the file.

### Recordings

`test/real/real5/` and `test/real/real6/` hold what was recorded on the Pi with
`tools/nav_bench/mppi/nav2_rec.py` (about 7 MB each):

| File | What |
|---|---|
| `bag/` | ROS 2 bag (MCAP, zstd-compressed, every message of the original): `/scan`, `/scan_filtered`, `/odom`, `/tf`, `/tf_static`, `/map`, `/plan`, `/amcl_pose`, `/cmd_vel*`, both costmaps, `/rosout` |
| `cpu.jsonl` | CPU of every process on the Pi, once a second |
| `nav2.yaml`, `navigate.xml` | the files Nav2 started with. They still have the box footprint with 0.1 m padding: the final footprint and 0.03 m padding were set with `ros2 param set` during the drive. Everything else is as now |
| `result.txt`, `result.png` | the numbers and picture from `tools/nav_bench/mppi/real.py` (Korean) |

```bash
ros2 bag info test/real/real6/bag
ros2 bag play test/real/real6/bag          # with RViz: map, plan, scan, tf
python3 tools/nav_bench/mppi/real.py test/real/real6
```

Positions in them are AMCL's estimate; there is no outside measurement.

## Gazebo

Arrived / goals. Original values = `nav2.yaml` before 2026-12-28; W3 = the tuned
values of 2026-12-28; the last column is W3 without new paths within 25 cm of the
goal, which is now in `navigate.xml`.

| Course | Original | W3 | W3 + no replan near goal |
|---|---|---|---|
| Narrow slot | 13/24 | **66/66** | 60/60 |
| Six waypoints, one at a time | 0/12 | **71/72** | 60/60 |
| Six waypoints, `waypoint_follower` (all six) | not measured | 4/4 laps, 115–164 s | 4/4 laps, 90–93 s |
| 9-goal loop with box and person | 6/12 | 45/45 | not counted |
| Return to start | not measured | 24/24 | not counted |
| All courses together | | 206/207 | 189/189 |
| Closest to a wall | | 2.1 cm (once) | 2.5 cm |
| Stopping error (average) | | 7 cm | 9 cm (11 cm returning to start) |

The original values gave up after three failed goals in a row, so they have fewer
goals, and they had 45 s per goal (60 s later).

Numbers are those of the report (`MPPI_보고서.pdf`). The raw data left now counts
a bit more for some courses (narrow slot 84/84, 9-goal loop 55/55 on the PC),
because later drives were added.

**This table is for W3 of 2026-12-28.** The final files (backing out, recovery
turns, global inflation 5.0, footprint with cut corners) were not put through the
whole set again: only the `sim/` checks below and short tries.

### With and without the rotation shim

W3 with only the shim taken out:

| | Without shim | W3 |
|---|---|---|
| Narrow slot, arrived | 35/36 | 66/66 |
| Narrow slot, closest to a wall | **0.0 cm (touched)** | 3.4 cm |
| Six waypoints, arrived | 35/36 | 89/90 |
| Six waypoints, stopping error | 4 cm | 6 cm |
| Turning within 15 cm of the goal (median) | 155° | 385° |

The shim is kept for the narrow slot. Its extra turning at the goal came from new
paths arriving while it turned; `navigate.xml` now plans no new path within 25 cm
of the goal (149° with that change).

### `sim/` with the final files, 2026-12-29

| Drive | Result |
|---|---|
| Six waypoints, one at a time | 6/6 |
| `wp1.yaml`, waypoint following | 7/7 twice, 162 s and 125 s, stopping 9–12 cm from the goals |
| `wp1.yaml` before waypoint 5 was moved | 6/7, waypoint 5 failed |

## How it was measured

- **Pass rules, set before looking at results:** every goal reached, no contact
  with walls or boxes, at least 3 cm to walls, no contact with a person while
  driving, whole Pi CPU at most 70 %, at most 1 % missed control cycles. W3 does not
  meet all of them: one time-out on the six waypoints, 2.1 cm to a wall once.
- **Seeds:** every seed draws different wheel and IMU errors and different blocked
  LiDAR beams (the folded arm).
- **Wall distance:** from Gazebo's true pose, the shortest distance between the
  footprint as a box (12.5 cm ahead, 20.5 cm behind, 16 cm to each side) and the
  walls. 0 means contact.
- Boxes and people were drawn into the scan, not placed in Gazebo.

## Raw data

`~/workspaces/waffle_mpx/nav_bench/mppi` on the laptop: `REPORT.md`,
`MPPI_보고서.pdf`, `out/` (Gazebo drives), `real/` (real-robot bags), `video/`
(with and without the shim). Not in this repository and not in git.
