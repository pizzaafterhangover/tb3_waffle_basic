#!/usr/bin/env python3
"""Top-down video of a real drive recorded by nav2_rec.py: map, AMCL pose, footprint, filtered scan, global path, goals.
  real_film.py FOLDER OUT_STEM SPEED TITLE     -> OUT_STEM.mp4 and OUT_STEM.gif (docs/real5.gif, docs/real6.gif)"""
import math, subprocess, sys
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
sys.path[:0] = [str(HERE), str(HERE.parent)]
from real import read, chain, legs, yaw  # noqa: E402
import matplotlib  # noqa: E402
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

FP = np.array([[-.205, -.16], [.08, -.16], [.125, -.08], [.125, .08], [.08, .16], [-.205, .16], [-.205, -.16]])
FPS = 10


def static_tf(bag, child):
    """Pose of `child` in base_footprint from /tf_static (x, y, yaw)."""
    links = {}
    for _, m in bag.get('/tf_static', []):
        for f in m.transforms:
            links[f.child_frame_id] = (f.header.frame_id, f.transform.translation.x, f.transform.translation.y, yaw(f.transform.rotation))
    x = y = a = 0.0
    while child in links and child != 'base_footprint':
        parent, tx, ty, ta = links[child]
        x, y = tx + math.cos(ta) * x - math.sin(ta) * y, ty + math.sin(ta) * x + math.cos(ta) * y
        a += ta
        child = parent
    assert child == 'base_footprint', f'no static chain to base_footprint from {child}'
    return x, y, a


def main(folder, stem, speed, title):
    bag = read(Path(folder))
    pose = chain(bag)
    goals = legs(bag)
    t0, t1 = goals[0]['began'] - 1, max(g['ended'] or pose[-1, 0] for g in goals) + 2
    info = bag['/map'][-1][1]
    r, o = info.info.resolution, info.info.origin.position
    grid = np.array(info.data).reshape(info.info.height, info.info.width)
    img = np.where(grid > 50, 0.92, np.where(grid < 0, 0.12, 0.2))
    ext = [o.x, o.x + grid.shape[1] * r, o.y, o.y + grid.shape[0] * r]
    scans = bag['/scan_filtered']
    lx, ly, la = static_tf(bag, scans[0][1].header.frame_id)
    plans = [(t, np.array([[p.pose.position.x, p.pose.position.y] for p in m.poses])) for t, m in bag.get('/plan', []) if m.poses]
    st, pt = np.array([t for t, _ in scans]), np.array([t for t, _ in plans])

    fig = plt.figure(figsize=(7.2, 6.4), dpi=100)
    ax = fig.add_axes([0, 0, 1, .93])
    w, h = fig.canvas.get_width_height()
    out = subprocess.Popen(['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgba', '-s', f'{w}x{h}', '-r', str(FPS),
                            '-i', '-', '-pix_fmt', 'yuv420p', '-vcodec', 'libx264', '-crf', '26', f'{stem}.mp4'], stdin=subprocess.PIPE)
    free = np.argwhere(grid >= 0)
    ys, xs = free[:, 0] * r + o.y, free[:, 1] * r + o.x
    view = [xs.min() - .3, xs.max() + .3, ys.min() - .3, ys.max() + .3]
    for t in np.arange(t0, t1, speed / FPS):
        ax.clear()
        ax.imshow(img, cmap='gray', vmin=0, vmax=1, origin='lower', extent=ext, interpolation='nearest')
        ax.set_xlim(view[:2]); ax.set_ylim(view[2:]); ax.set_aspect('equal'); ax.axis('off')
        k = np.searchsorted(pose[:, 0], t) - 1
        if k < 0:
            continue
        done = pose[:k + 1]
        ax.plot(done[:, 1], done[:, 2], color='#4aa8ff', lw=1.6)
        j = np.searchsorted(pt, t) - 1
        if j >= 0:
            ax.plot(plans[j][1][:, 0], plans[j][1][:, 1], color='white', lw=0.8)
        _, x, y, a = pose[k]
        c, s = math.cos(a), math.sin(a)
        i = np.searchsorted(st, t) - 1
        if i >= 0:
            m = scans[i][1]
            ang = m.angle_min + np.arange(len(m.ranges)) * m.angle_increment
            rg = np.array(m.ranges)
            ok = np.isfinite(rg)
            px, py = lx + np.cos(la + ang[ok]) * rg[ok], ly + np.sin(la + ang[ok]) * rg[ok]
            ax.scatter(x + c * px - s * py, y + s * px + c * py, s=6, color='#ff5a4f', lw=0)
        fp = FP @ np.array([[c, s], [-s, c]]) + [x, y]
        ax.fill(fp[:, 0], fp[:, 1], color='#ffd23f', alpha=.85)
        ax.plot([x, x + .15 * c], [y, y + .15 * s], color='black', lw=1.2)
        now = 0
        for n, g in enumerate(goals, 1):
            reached = g['ended'] is not None and g['ended'] <= t
            if g['began'] <= t:
                now = n
            ax.scatter(*g['goal'], s=90, marker='o', facecolor='#3ddc84' if reached else 'none', edgecolor='#3ddc84', lw=1.5, zorder=5)
            ax.text(g['goal'][0] + .07, g['goal'][1] + .07, str(n), color='#3ddc84', fontsize=10, weight='bold', zorder=6)
        fig.suptitle(f'{title}   goal {now}/{len(goals)}   {t - t0:5.1f} s   (x{speed:g})', fontsize=11, y=.985)
        fig.canvas.draw()
        out.stdin.write(fig.canvas.buffer_rgba().tobytes())
    out.stdin.close(); out.wait()
    subprocess.run(['ffmpeg', '-y', '-loglevel', 'error', '-i', f'{stem}.mp4', '-vf',
                    'fps=10,scale=560:-1:flags=lanczos,split[a][b];[a]palettegen=max_colors=48[p];[b][p]paletteuse=dither=none',
                    f'{stem}.gif'], check=True)


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4])
