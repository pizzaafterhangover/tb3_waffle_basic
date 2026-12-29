#!/usr/bin/env python3
"""The numbers of a real drive recorded by nav2_rec.py.   real.py FOLDER   -> table on the screen, FOLDER/result.png
The true pose is unknown: positions are what AMCL and the odometry say. Only the gap to the nearest thing comes straight from the lidar."""
import json, math, re, subprocess, sys
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from drive import FOOTPRINT, clearance
BLIND = (math.radians(138), math.radians(204))  # behind the arm, as removed by nav2.launch.py
yaw = lambda q: 2 * math.atan2(q.z, q.w)


def read(folder):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message
    bag = folder / 'bag'
    if not (bag / 'metadata.yaml').exists():  # the battery died while recording
        subprocess.run(['ros2', 'bag', 'reindex', '-s', 'mcap', str(bag)], check=True)
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=str(bag), storage_id='mcap'), rosbag2_py.ConverterOptions('', ''))
    kinds, out = {t.name: t.type for t in r.get_all_topics_and_types()}, {}
    keep = {'/scan', '/scan_filtered', '/tf', '/tf_static', '/map', '/plan', '/cmd_vel', '/rosout', '/odom', '/collision_monitor_state'}
    while r.has_next():
        topic, raw, t = r.read_next()
        if topic in keep: out.setdefault(topic, []).append((t * 1e-9, deserialize_message(raw, get_message(kinds[topic]))))
    for v in out.values(): v.sort(key=lambda x: x[0])  # the pieces of a rebuilt bag come out of order
    return out


def chain(bag):
    """map -> base as (t, x, y, yaw), at every odometry transform."""
    corr, odom = [], []
    for t, m in bag.get('/tf', []):
        for f in m.transforms:
            p = (t, f.transform.translation.x, f.transform.translation.y, yaw(f.transform.rotation))
            if f.header.frame_id == 'map' and f.child_frame_id == 'odom': corr.append(p)
            elif f.header.frame_id == 'odom': odom.append(p)
    if not corr or not odom: sys.exit('위치 추정이 없습니다: 초기 위치를 찍지 않았거나, bringup이나 Nav2가 켜지지 않았습니다.')
    corr, odom = np.array(corr), np.array(odom); odom = odom[odom[:, 0] >= corr[0, 0]]
    c = corr[np.searchsorted(corr[:, 0], odom[:, 0], 'right') - 1]; cs, sn = np.cos(c[:, 3]), np.sin(c[:, 3])
    return np.c_[odom[:, 0], c[:, 1] + cs * odom[:, 1] - sn * odom[:, 2], c[:, 2] + sn * odom[:, 1] + cs * odom[:, 2], np.unwrap(c[:, 3] + odom[:, 3])]


def legs(bag):
    """Goals from the log of bt_navigator."""
    out = []
    for t, m in bag.get('/rosout', []):
        if m.name != 'bt_navigator': continue
        go = re.search(r'Begin navigating from current location .* to \((-?[\d.]+), (-?[\d.]+)\)', m.msg)
        end = re.search(r'Goal (succeeded|failed|canceled)', m.msg)
        if go:
            if out and out[-1]['ended'] is None: out[-1].update(ended=t, status='교체')
            out.append(dict(began=t, goal=(float(go[1]), float(go[2])), ended=None, status='기록 끝'))
        elif end and out and out[-1]['ended'] is None: out[-1].update(ended=t, status={'succeeded': '도착', 'failed': '실패', 'canceled': '취소'}[end[1]])
    return out


def gap(m, lidar):
    """Points of a scan in base_link and the distance from the outline of the robot to the nearest thing."""
    a = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment; d = np.array(m.ranges); b = a % math.tau
    ok = np.isfinite(d) & (d > .12) & (d < 3.5) & ~((b > BLIND[0]) & (b < BLIND[1])); x, y = lidar + d[ok] * np.cos(a[ok]), d[ok] * np.sin(a[ok])
    x0, y0, x1, y1 = FOOTPRINT; out = np.hypot(np.maximum(0, np.maximum(x0 - x, x - x1)), np.maximum(0, np.maximum(y0 - y, y - y1)))
    out = np.sort(out[out > 0])  # points inside the outline are the robot itself; the third beam, because a single one can be noise
    return x, y, out[2] if len(out) > 10 else float('nan')


def main(folder):
    bag = read(folder); track = chain(bag); goals = legs(bag); last = track[-1, 0]
    if not goals: sys.exit('이 기록에는 목표가 없습니다.')
    if '/map' not in bag: sys.exit('기록에 지도가 없습니다.')
    for g in goals: g['ended'] = g['ended'] or last
    log = bag['/rosout']; plans = [(t, np.array([(p.pose.position.x, p.pose.position.y) for p in m.poses]), yaw(m.poses[-1].pose.orientation)) for t, m in bag.get('/plan', []) if m.poses]
    info = bag['/map'][-1][1]; grid = np.array(info.data).reshape(info.info.height, info.info.width); r = info.info.resolution; o = info.info.origin.position
    ys, xs = np.nonzero(grid > 60); walls = np.c_[o.x + (xs + .5) * r, o.y + (ys + .5) * r].astype(np.float32); tree = cKDTree(walls)
    lidar = next((f.transform.translation.x for _, m in bag.get('/tf_static', []) for f in m.transforms if f.child_frame_id == 'base_scan'), -.064)
    seen = []  # time, gap to the nearest thing, median distance of the scan points to the walls of the map
    for t, m in bag.get('/scan', []):
        if track[0, 0] <= t <= last:
            x, y, near = gap(m, lidar)
            if not len(x): continue
            q = track[min(np.searchsorted(track[:, 0], t), len(track) - 1)]; c, s = math.cos(q[3]), math.sin(q[3])
            seen.append((t, near, np.median(tree.query(np.c_[q[1] + c * x - s * y, q[2] + s * x + c * y])[0])))
    seen = np.array(seen).reshape(-1, 3)
    during = lambda t: np.any([(t >= g['began']) & (t <= g['ended']) for g in goals], axis=0)
    print(f'{folder.name}: 목표 {len(goals)}개, 도착 {sum(g["status"] == "도착" for g in goals)}개\n')
    print('목표  결과    시간   서 있던 시간  목표 앞 회전  도착 오차(추정)  라이다로 잰 최소 거리  지도 벽까지(추정)')
    for i, g in enumerate(goals, 1):
        k = track[(track[:, 0] >= g['began']) & (track[:, 0] <= g['ended'])]
        if len(k) < 10: print(f'{i:3d}   {g["status"]}  (너무 짧아 계산하지 않음)'); continue
        a, b = np.searchsorted(k[:, 0], k[:, 0] - .25), np.minimum(np.searchsorted(k[:, 0], k[:, 0] + .25), len(k) - 1); dt = np.maximum(k[b, 0] - k[a, 0], .05)
        still = (np.linalg.norm(k[b, 1:3] - k[a, 1:3], axis=1) / dt < .02) & (np.abs(k[b, 3] - k[a, 3]) / dt < .1); far = np.linalg.norm(k[:, 1:3] - g['goal'], axis=1)
        turned = np.degrees(np.abs(np.diff(k[far < .15, 3])).sum()); want = next((h for t, _, h in reversed(plans) if g['began'] <= t <= g['ended']), None)
        off = abs(math.degrees(math.remainder(k[-1, 3] - want, math.tau))) if want is not None else float('nan')
        near = seen[(seen[:, 0] >= g['began']) & (seen[:, 0] <= g['ended']) & np.isfinite(seen[:, 1]), 1]
        print(f"{i:3d}   {g['status']}  {g['ended'] - g['began']:5.1f}초  {np.diff(k[:, 0], prepend=k[0, 0])[still].sum():6.1f}초  {turned:9.0f}도  {100 * far[-1]:6.1f}cm {off:3.0f}도  {100 * near.min() if len(near) else float('nan'):14.1f}cm  {100 * clearance(k[::3], walls).min():14.1f}cm")
    def rate(topic):
        t = np.array([t for t, _ in bag.get(topic, [])]); t = t[during(t)] if len(t) else t; d = np.diff(t); d = d[d < 5]
        return f'{1 / np.median(d):.1f}번/초, 가장 긴 공백 {d.max():.2f}초' if len(d) > 3 else '기록 없음'
    print()
    for n, t in (('라이다', '/scan'), ('거른 라이다', '/scan_filtered'), ('바퀴 위치', '/odom'), ('전역 경로', '/plan'), ('속도 명령', '/cmd_vel')): print(f'{n}: {rate(t)}')
    fit = seen[during(seen[:, 0]), 2]
    if len(fit): print(f'지도와 라이다의 어긋남: 중앙값 {100 * np.median(fit):.1f}cm, 95% {100 * np.percentile(fit, 95):.1f}cm')
    count = lambda text: sum(text in m.msg for _, m in log); acts = [m.action_type for _, m in bag.get('/collision_monitor_state', [])]
    print(f"놓친 제어 주기 {count('Control loop missed')}번, 진행 못 함 {count('Failed to make progress')}번, 충돌 감시 개입 {sum(b > 0 and a != b for a, b in zip([0] + acts, acts))}번")
    warned = {}
    for t, m in log:
        if m.level >= 30: k = (m.name, re.sub(r'-?\d[\d.]*', '#', m.msg)[:110]); warned[k] = warned.get(k, 0) + 1
    for (n, text), c in sorted(warned.items(), key=lambda x: -x[1])[:8]: print(f'  경고 {c}번 {n}: {text}')
    cpu = [json.loads(l) for l in (folder / 'cpu.jsonl').read_text().splitlines() if l.endswith('}}')]; t = np.array([c['t'] for c in cpu])
    busy = [c for c, k in zip(cpu, during(t)) if k] if cpu else []
    if busy:
        whole = np.array([c['all'] for c in busy]); mean = {n: np.mean([c['use'].get(n, 0) for c in busy]) for n in {k for c in busy for k in c['use']}}
        print(f"\nCPU 주행 중: 평균 {whole.mean():.0f}%, 95% {np.percentile(whole, 95):.0f}%, 최대 {whole.max():.0f}% (한도 70%), 기록 전체 최대 {max(c['all'] for c in cpu):.0f}%")
        print(f"온도 최대 {max(c['temp'] for c in cpu):.0f}도, 클럭 최소 {min(c['mhz'] for c in busy)}MHz, 남은 메모리 최소 {min(c['free_mb'] for c in busy)}MB\n코어 하나를 100%로 본 프로세스별 평균:")
        for n, v in sorted(mean.items(), key=lambda x: -x[1])[:16]: print(f'  {v:5.1f}%  {n}' + ('  (기록 자체)' if 'bag' in n or 'nav2_rec' in n else ''))
    import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
    plt.rcParams.update({'font.family': 'Noto Sans CJK JP', 'font.size': 11, 'axes.spines.top': False, 'axes.spines.right': False})
    fig, (a, b) = plt.subplots(2, 1, figsize=(9, 10.5), facecolor='#fcfcfb', gridspec_kw=dict(height_ratios=[2.6, 1])); a.scatter(*walls.T, s=5, marker='s', color='#898781', lw=0)
    for i, g in enumerate(goals):
        k = track[(track[:, 0] >= g['began']) & (track[:, 0] <= g['ended'])]; a.plot(k[:, 1], k[:, 2], color='#2a78d6', lw=3, alpha=.7, label=None if i else '지나온 길 (추정)')
        p = next((p for t, p, _ in plans if g['began'] <= t <= g['ended']), None)
        if p is not None: a.plot(*p.T, color='#0b0b0b', lw=1, label=None if i else '처음 받은 전역 경로')
        a.plot(*g['goal'], 'o' if g['status'] == '도착' else 'X', mfc='none', mec='#0b0b0b', mew=2, ms=12); a.annotate(f'{i + 1}', g['goal'], xytext=(9, 7), textcoords='offset points', fontweight='bold')
    a.set_aspect('equal'); a.axis('off'); a.legend(frameon=False, loc='upper center', bbox_to_anchor=(.5, 0), ncol=2); a.set_title('동그라미: 도착한 목표, X: 도착하지 못한 목표', fontsize=11)
    if cpu:
        b.plot(t - t[0], [c['all'] for c in cpu], color='#2a78d6', lw=2); b.axhline(70, color='#52514e', lw=1, ls='--'); b.text(0, 71, '한도 70%', color='#52514e', va='bottom')
        for g in goals: b.axvspan(g['began'] - t[0], g['ended'] - t[0], color='#e1e0d9', alpha=.5, lw=0)
        b.set(ylim=(0, 100), xlabel='기록을 시작한 뒤 (초), 회색은 목표로 가던 때', ylabel='CPU 전체 (%)')
    fig.tight_layout(); fig.savefig(folder / 'result.png', dpi=130); print(f'\n그림: {folder / "result.png"}')


if __name__ == '__main__': main(Path(sys.argv[1]).expanduser().resolve())
