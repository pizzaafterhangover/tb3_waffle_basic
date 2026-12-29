"""Does a wrong AMCL heading close the way to the next goal? A calculation, not a drive.

One scan is taken from the true pose and drawn into the saved map from the wrong pose. Free space for the robot is then everything
farther from a marked cell than its inner radius (12.5 cm) + footprint_padding. Run in nav_bench with ROS sourced:
python3 final/blocked.py > final/blocked.txt
"""
import glob
import os
import re
import sys
from pathlib import Path

import numpy as np
from scipy.ndimage import distance_transform_edt, label

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT.parent / 'src/lessons'
sys.path[:0] = [str(ROOT), str(SRC / '19-open-rmf')]
from arena_map import wall_boxes  # noqa: E402
from fake_world import cast  # noqa: E402

CELL, X0, Y0 = 0.025, -0.431, -0.782  # arena_1216_final.yaml
raw = (SRC / '20-task-allocation/arena/arena_1216_final.pgm').read_bytes()
head = re.match(rb'P5\s+(?:#.*\n)*\s*(\d+)\s+(\d+)\s+(\d+)\s', raw)
WIDE, HIGH = int(head[1]), int(head[2])
WALL = (255 - np.frombuffer(raw, np.uint8, WIDE * HIGH, head.end()).reshape(HIGH, WIDE)[::-1]) / 255 > 0.65
BOXES, LIDAR, START = np.array(list(wall_boxes())), -0.024, (0.26, 2.44)  # START: the world pose of the map's origin


def state(true, est, goal, padding):
    beams = np.radians(np.arange(360))
    x, y, yaw = true
    r = np.asarray(cast(x + LIDAR * np.cos(yaw), y + LIDAR * np.sin(yaw), beams + yaw, BOXES), float)
    seen, (x, y, yaw) = (r > 0.12) & (r < 2.5), est
    px = x + LIDAR * np.cos(yaw) + r[seen] * np.cos(beams[seen] + yaw)
    py = y + LIDAR * np.sin(yaw) + r[seen] * np.sin(beams[seen] + yaw)
    row, col = ((py - Y0) / CELL).astype(int), ((px - X0) / CELL).astype(int)
    inside, marked = (row >= 0) & (row < HIGH) & (col >= 0) & (col < WIDE), WALL.copy()
    marked[row[inside], col[inside]] = True
    free = label(distance_transform_edt(~marked) * CELL > 0.125 + padding)[0]
    a, b = (free[int((q[1] - Y0) / CELL), int((q[0] - X0) / CELL)] for q in (est, goal))
    return 'start closed' if a == 0 else 'goal closed' if b == 0 else 'way closed' if a != b else 'open'


def poses(run, when):
    """True pose and AMCL pose, both at the last AMCL answer before `when`."""
    track, amcl = np.load(run + '.drive.npz')['track'], np.load(run + '.stack.npz')['poses']
    p = amcl[max(0, np.searchsorted(amcl[:, 0], when) - 1)]
    t = track[min(np.searchsorted(track[:, 0], p[0]), len(track) - 1)]
    return tuple(t[1:4]), (p[1] + START[0], p[2] + START[1], p[3]), float(np.degrees(np.angle(np.exp(1j * (p[3] - t[3])))))


if __name__ == '__main__':
    sample = np.load(ROOT / 'results/A3_P_forward_s21.drive.npz')
    goals = [sample[f'plan_{i}'][-1] for i in range(14)]
    failed = str(ROOT / 'results/A4_P_forward_s23')
    true, est, error = poses(failed, np.inf)
    print(f'A4 s23, stuck before goal 12, heading error {error:.1f} deg: padding 10 cm {state(true, est, goals[11], 0.10)}, 1 cm {state(true, est, goals[11], 0.01)}')
    assert state(true, est, goals[11], 0.10) != 'open' and state(true, true, goals[11], 0.10) == 'open'
    print('\nsmallest heading error (deg) that closes a leg, position exact, robot already facing the next goal; None: open up to 20')
    for padding in (0.01, 0.03, 0.05, 0.07, 0.10):
        row = []
        for a, b in zip(goals, goals[1:]):
            yaw = np.arctan2(b[1] - a[1], b[0] - a[0])
            row.append(next((e for e in range(2, 21) if any(state((*a, yaw), (*a, yaw + np.radians(s * e)), b, padding) != 'open' for s in (1, -1))), None))
        print(f'padding {100 * padding:2.0f} cm: worst {min(r for r in row if r)}, legs 2-14 {row}')
    print('\nlegs that did get a path: heading error at the start, and what the calculation says')
    total = 0
    for name in ('A0', 'A1', 'A2', 'A3', 'A3_F2', 'A3_F5', 'A3_T35', 'A3_T25', 'A4', 'A3_M', 'A8'):
        errors, closed = [], []
        for file in sorted(glob.glob(f'{ROOT}/results/{name}_[PL]_forward_s*.drive.npz')):
            if file.endswith('_kick.drive.npz'):  # a wrong heading was forced on these
                continue
            run, data = file[:-len('.drive.npz')], np.load(file)
            track_end = data['track'][-1, 0]
            for i in range(1, 14):
                if i >= len(data['plan_times']) or track_end - data['plan_times'][i] < 1:  # the last ten paths only time the planner
                    continue
                t, e, error = poses(run, data['plan_times'][i])
                errors.append(abs(error))
                if state(t, e, data[f'plan_{i}'][-1], 0.01 if name == 'A0' else 0.10) != 'open':
                    closed.append((os.path.basename(run), i + 1, round(error, 1)))
        total += len(errors) * (name != 'A0')
        if not errors:
            continue
        print(f'{name:7s} {len(errors):3d} legs, mean {np.mean(errors):.1f}, 95 % {np.percentile(errors, 95):.1f}, max {max(errors):.1f} deg; calculated closed: {closed}')
    print('legs with padding 10 cm:', total)
