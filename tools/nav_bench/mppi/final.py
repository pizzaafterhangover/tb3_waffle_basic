#!/usr/bin/env python3
"""apply.py plus the comments that the new values need.   final.py VARIANT OUT.yaml"""
import subprocess, sys
from pathlib import Path
import yaml
variant, out = sys.argv[1], Path(sys.argv[2])
subprocess.run([sys.executable, 'apply.py', variant, str(out)], check=True)
s = out.read_text(); before = yaml.safe_load(s)


def put(old, new):
    global s
    assert s.count(old) == 1, (s.count(old), old)
    s = s.replace(old, new)


put("""# except the planners: NavFn with A* and the MPPI controller here, NavFn Dijkstra and RPP
# in the tests. Every LiDAR user reads /scan_filtered, which nav2.launch.py makes from /scan
# without the folded arm.
""", """# except the planner (NavFn with A* here, Dijkstra there) and the controller: MPPI behind a rotation shim.
# Those values were tuned in Gazebo and load-tested on the Pi on 2026-12-28 (waffle_mpx/nav_bench/mppi),
# not yet driven on the real robot. Every LiDAR user reads /scan_filtered, which nav2.launch.py makes
# from /scan without the folded arm.
""")
put("    controller_frequency: 10.0\n", "    # Same step as model_dt below. With 30 time steps this halves the controller's load on the Pi (40 -> 19 % of a core).\n    controller_frequency: 10.0\n")
put("a half turn takes about 6 s.", "a half turn takes about 4 s.")
put("      rotate_to_heading_once: true\n", "      # Toward the path only at the start of a goal, not after every new path.\n      rotate_to_heading_once: true\n")
put("      xy_goal_tolerance: 0.06\n", "      # AMCL moves 3-5 cm while the robot turns on the spot: 0.045 without a buffer fell in and out of the goal.\n      xy_goal_tolerance: 0.06\n")
a = s.index("    # MPPI: not part of the A8 tests"); b = s.index("    FollowPath:\n")
s = s[:a] + """    # The shim turns on the spot toward the path or the goal heading, then MPPI drives. In Gazebo MPPI alone
    # often stopped beside a goal and did not turn: with forward speeds only, standing still scored best.
    # If turning would hit something, the shim leaves it to MPPI.
    # MPPI samples batch_size noisy control sequences, rolls each out time_steps x model_dt ahead and blends them
    # by critic cost. Forward only: vx_min 0. CPU grows with batch_size x time_steps; lower batch_size first if the Pi lags.
""" + s[b:]
put("        # 40 x 0.05 s = 2 s ahead, about 52 cm at 0.26 m/s. 20 steps (26 cm) was too short for the path critics.\n",
    "        # 30 x 0.1 s = 3 s ahead, about 78 cm at 0.26 m/s.\n")
put("          near_collision_cost: 254\n", "          # Default 253 is the ring ~12 cm from walls: there the robot stood still 50 cm before narrow goals.\n          near_collision_cost: 254\n")
put("    # Same turn limits as MPPI and the velocity smoother (0.55 rad/s, 3.5 rad/s^2).\n", "    # Slower than the shim and the velocity smoother (1.0 rad/s); navigate.xml does not use these behaviors.\n")
put("          near_goal_distance: 0.4\n", "          # Closer to the goal than this only touching a wall costs. At 1.0 the robot cut a wall end by 1.4 cm.\n          near_goal_distance: 0.4\n")
put("      # Same 5 cm cells as the map and the global costmap (A8 tested 0.025).\n", "      # Finer than the map: with 5 cm cells a wall piece looked too near and turning in narrow slots was blocked.\n")
out.write_text(s)
assert yaml.safe_load(s) == before
print('comments done')
