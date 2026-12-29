"""Build configs/ID.yaml (Nav2 parameters) and configs/ID.json (launch options) from experiments.json.

usage: configs.py [ID ...]     every experiment without an ID
Run it on the PC and copy configs/ to the Pi; the Pi has no copy of the lesson files it reads.
N0 is not a copy: it runs the assembly step inside real_nav2.bash, so it is always what the real robots get.
"""
import copy
import json
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent
LESSON = ROOT.parent / 'src/lessons/20-task-allocation'
SERVERS = ['controller_server', 'smoother_server', 'planner_server', 'route_server', 'behavior_server', 'velocity_smoother',
           'collision_monitor', 'bt_navigator', 'waypoint_follower', 'docking_server', 'following_server']
LAUNCH = {'servers': SERVERS, 'composition': False, 'intra_process': False, 'grid_period': 1.0}
NEW = {'global_costmap.footprint_padding', 'global_costmap.near_layer', 'global_costmap.lethal_cost_threshold', 'local_costmap.obstacle_layer', 'collision_monitor.StopZone'}  # not in N0, so not a typing mistake


def baseline():
    code = (LESSON / 'real_nav2.bash').read_text().split("<<'PY'\n", 1)[1].split('\nPY\n', 1)[0]
    with tempfile.NamedTemporaryFile(suffix='.yaml') as f:
        subprocess.run([sys.executable, '-', f.name], input=code, text=True, cwd=LESSON, check=True, stdout=subprocess.DEVNULL,
                       env={**os.environ, 'WAFFLE_NAME': 'bench', 'ROS_DOMAIN_ID': '0'})
        cfg = yaml.safe_load(Path(f.name).read_text())
    for name in ('local_costmap', 'global_costmap'):  # bringup_launch.py fills these in from its arguments
        for part in cfg[name][name]['ros__parameters'].values():
            if isinstance(part, dict) and str(part.get('enabled')).endswith('_ZONE_ENABLED'):
                part['enabled'] = False
    bt = cfg['bt_navigator']['ros__parameters']
    del bt['bt_search_directories']  # its value needs launch substitution and equals the default
    del bt['default_nav_to_pose_bt_xml']  # a path on this PC; the launch file sets it
    for name in ('map_saver', 'loopback_simulator'):
        del cfg[name]
    # RViz sets the first pose on the real robot; here the shifted map of write_map() begins at the pose of the robot.
    cfg['amcl']['ros__parameters'].update(set_initial_pose=True, initial_pose={'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0},
                                          saved_pose_filepath='/tmp/nav_bench_amcl_pose.yaml')
    return cfg


def write_map(folder):
    """The map of the real robots with its origin moved to the start of the robot, where Cartographer's map begins too."""
    sys.path.insert(0, str(LESSON.parent / '19-open-rmf'))
    from arena_map import GRAPH20
    start = yaml.safe_load(GRAPH20.read_text())['levels']['L1']['vertices'][0]
    info = yaml.safe_load((LESSON / 'arena/arena_1216_final.yaml').read_text())
    info['origin'] = [info['origin'][0] - start[0], info['origin'][1] - start[1], 0.0]
    shutil.copy(LESSON / 'arena' / info['image'], folder / info['image'])
    (folder / 'arena.map.yaml').write_text(yaml.safe_dump(info))


def resolve(specs, name):
    """Changes against N0 and launch options, following the chain of bases."""
    spec = specs[name]
    changes, launch = resolve(specs, spec['base']) if 'base' in spec else ({}, dict(LAUNCH))
    return {**changes, **spec.get('set', {})}, {**launch, **spec.get('launch', {})}


def node_params(cfg, node):
    cfg = cfg[node]
    return (cfg[node] if node.endswith('_costmap') else cfg)['ros__parameters']


def apply(cfg, changes):
    cfg = copy.deepcopy(cfg)
    for key, value in changes.items():
        node, *path, last = key.split('.')
        part = node_params(cfg, node)
        for step in path:
            part = part[step]
        if last not in part and key not in NEW:
            raise SystemExit(f'{key} is not in N0: a typing mistake?')
        part[last] = value
    return cfg


def build(names=()):
    specs = json.loads((ROOT / 'experiments.json').read_text())
    base = baseline()
    (ROOT / 'configs').mkdir(exist_ok=True)
    shutil.copy(LESSON / 'arena/navigate.xml', ROOT / 'configs/navigate.xml')
    for tree in (ROOT / 'trees').glob('*.xml'):
        shutil.copy(tree, ROOT / 'configs')
    for name in names or specs:
        changes, launch = resolve(specs, name)
        unknown = set(launch) - set(LAUNCH) - {'amcl', 'tree', 'manager_delay'} or set(launch['servers']) - set(SERVERS)
        if unknown:
            raise SystemExit(f'{name}: unknown launch option or server {unknown}')
        cfg = apply(base, changes)
        if launch.get('amcl'):
            write_map(ROOT / 'configs')
        else:  # Cartographer does their work
            del cfg['amcl'], cfg['map_server']
        (ROOT / f'configs/{name}.yaml').write_text(yaml.safe_dump(cfg, sort_keys=False))
        (ROOT / f'configs/{name}.json').write_text(json.dumps(
            {'id': name, 'changes': changes, 'launch': launch, 'pc_only': specs[name].get('pc_only', False)}, indent=1))
    return len(names or specs)


if __name__ == '__main__':
    print(build(sys.argv[1:]), 'configs')
