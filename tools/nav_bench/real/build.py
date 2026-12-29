"""build.py ID: put the tested settings of configs/ID into this folder, ready to copy to the Pi of the robot."""
import json
import shutil
import sys
from pathlib import Path

import yaml

HERE, name = Path(__file__).resolve().parent, sys.argv[1]
BENCH, ARENA = HERE.parent, HERE.parents[1] / 'src/lessons/20-task-allocation/arena'
cfg, options = yaml.safe_load((BENCH / f'configs/{name}.yaml').read_text()), json.loads((BENCH / f'configs/{name}.json').read_text())
assert options['launch']['amcl'] and not options['launch']['composition'] and len(options['launch']['servers']) == 5
amcl = cfg['amcl']['ros__parameters']
amcl.update(set_initial_pose=False, saved_pose_filepath='/tmp/nav2_amcl_pose.yaml')  # the tests set the pose of the simulated robot
del amcl['initial_pose']
# The user set 0.26 m/s (the wheels' limit) on the real robot on 2026-12-24. All tests in nav_bench ran at 0.12 m/s.
cfg['controller_server']['ros__parameters']['FollowPath']['max_linear_vel'] = cfg['velocity_smoother']['ros__parameters']['max_velocity'][0] = 0.26
# The lidar sees the folded arm, so Nav2 reads the scan that nav2.launch.py cleans. AMCL keeps the 3.5 m of the tests.
costmaps = [cfg[c][c]['ros__parameters'] for c in ('local_costmap', 'global_costmap')]
for scan in (costmaps[0]['voxel_layer']['scan'], costmaps[1]['obstacle_layer']['scan'], cfg['collision_monitor']['ros__parameters']['scan']):
    scan['topic'] = 'scan_filtered'
amcl.update(scan_topic='scan_filtered', laser_max_range=3.5)
# trees/go.xml plans twice a second, so the global map must be as fresh, and it backs out of corners at 5 cm/s (the smoother allowed no driving back).
costmaps[1]['update_frequency'] = 2.0
cfg['velocity_smoother']['ros__parameters']['min_velocity'][0] = -0.05
behaviors = cfg['behavior_server']['ros__parameters']
for unused in ('drive_on_heading', 'assisted_teleop', 'wait'):
    del behaviors[unused]
behaviors.update(behavior_plugins=['spin', 'backup'], max_rotational_vel=0.5)
behaviors['backup']['minimum_speed'] = 0.05
(HERE / 'nav2.yaml').write_text(f'# Made by nav_bench/real/build.py from {name}. Change experiments.json there, not this file.\n' + yaml.safe_dump(cfg, sort_keys=False))
# The user wants it to get there somehow, around what moves, and back on the better way when it is clear (2026-12-24). The tested tree of A8 is trees/wait.xml.
shutil.copy(BENCH / 'trees/go.xml', HERE / 'tree.xml')
shutil.copy(BENCH / 'locks.py', HERE)
for file in ('arena_1216_final.yaml', 'arena_1216_final.pgm'):
    shutil.copy(ARENA / file, HERE)
print('built from', name)
