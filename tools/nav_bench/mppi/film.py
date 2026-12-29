#!/usr/bin/env python3
"""Films a drive in Gazebo from above.
  lab.py VARIANT SEED --domain D --course six_r --film       the drive: out/STEM_plan.mkv (camera), .times, .json, .npz
  film.py make OUT.mp4 SPEED 'TITLE=STEM' ['TITLE=STEM']      the video with goals, true track, latest global plan, clock; two drives stand side by side
  film.py facts STEM...                                       the numbers of the report"""
import json, math, queue, re, signal, subprocess, sys, time
from pathlib import Path
import numpy as np
HERE = Path(__file__).resolve().parent
FPS, W, H, PX, HIGH, MID = 15, 1000, 850, 200, 20.0, (1.7875, 1.4915)  # 200 pixels per metre on the floor; MID: middle of arena_real_1


def with_camera(world):
    walls = '<material><ambient>.16 .2 .26 1</ambient><diffuse>.16 .2 .26 1</diffuse></material>'
    world, n = re.subn(r'(<visual name="visual_\d+">.*?</geometry>)(</visual>)', rf'\1{walls}\2', world)
    assert n and world.count('</world>') == 1
    return world.replace('</world>', f'''<model name="film"><static>1</static><pose>{MID[0]} {MID[1]} {HIGH} 0 {math.pi / 2} {math.pi / 2}</pose><link name="l"><sensor name="film" type="camera">
      <always_on>1</always_on><update_rate>{FPS}</update_rate><topic>film</topic><camera><horizontal_fov>{2 * math.atan(W / PX / 2 / HIGH)}</horizontal_fov>
      <image><width>{W}</width><height>{H}</height><format>R8G8B8</format></image><clip><near>1</near><far>50</far></clip></camera></sensor></link></model></world>''')


def record(stem):
    from collections import deque
    from gz.msgs.image_pb2 import Image
    from gz.msgs.odometry_pb2 import Odometry
    from gz.transport import Node
    frames, stop, delays = queue.Queue(), [], deque([1e18], maxlen=50)
    stamp = lambda m: m.header.stamp.sec + m.header.stamp.nsec * 1e-9
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    video = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{W}x{H}', '-r', str(FPS), '-i', '-', '-c:v', 'libx264', '-preset', 'ultrafast', '-crf', '14', stem + '.mkv'],
                             stdin=subprocess.PIPE, start_new_session=True)
    node = Node()
    assert node.subscribe(Image, '/film', lambda m: frames.put((stamp(m) + min(delays), m.data)))
    assert node.subscribe(Odometry, '/truth_odom', lambda m: delays.append(time.time() - stamp(m)))  # the wall time of a picture, reckoned as lab.py does for the true pose
    with open(stem + '.times', 'w') as times:
        while not stop or not frames.empty():
            try: now, data = frames.get(timeout=.2)
            except queue.Empty: continue
            video.stdin.write(data); times.write(f'{now}\n')
    video.stdin.close(); video.wait()


class Drive:
    def __init__(self, title, stem):
        import lab
        self.title, self.path = title, HERE / 'out' / stem
        d, z = json.loads(Path(f'{self.path}.json').read_text()), np.load(f'{self.path}.npz')
        self.legs, self.goals, t = d['records'], lab.COURSES[d['course']], z['track']
        self.t, self.xy, self.yaw = t[:, 0], t[:, 1:3], np.unwrap(t[:, 3])
        self.planned, self.plans = z['plan_times'], [z[f'plan_{i}'] for i in range(len(z['plan_times']))]
        self.start, self.end = self.legs[0]['began'], self.legs[-1]['ended']
        a, b = (np.clip(np.searchsorted(self.t, self.t + s), 0, len(t) - 1) for s in (-.25, .25))
        dt = np.maximum(self.t[b] - self.t[a], .05)
        v, w = np.linalg.norm(self.xy[b] - self.xy[a], axis=1) / dt, np.abs(self.yaw[b] - self.yaw[a]) / dt
        self.state = np.where(v > .03, 0, np.where(w > .15, 1, 2))  # drives, turns on the spot, stands

    def facts(self):
        print(f"\n{self.path.name}: {sum(r['status'] == 'ok' for r in self.legs)}/{len(self.goals)}, {self.end - self.start:.0f}s, 벽 최소 {100 * min(r['wall_min'] for r in self.legs):.1f}cm")
        for i, r in enumerate(self.legs):
            k = (self.t >= r['began']) & (self.t <= r['ended'])
            near = k & (np.linalg.norm(self.xy - self.goals[i][:2], axis=1) < .15)
            turned = np.degrees(np.abs(np.diff(self.yaw[near])).sum())
            s = [np.diff(self.t, prepend=self.t[0])[k & (self.state == j)].sum() for j in range(3)]
            print(f"  {i + 1} {r['status']:7s} {r['seconds']:5.1f}s = 이동 {s[0]:4.1f} + 제자리 회전 {s[1]:4.1f} + 멈춤 {s[2]:4.1f} | 목표 15cm 안 {np.diff(self.t, prepend=self.t[0])[near].sum():4.1f}s, 그동안 돈 각도 {turned:4.0f}도 | 벽 {100 * r['wall_min']:4.1f}cm 오차 {100 * r['error_m']:.1f}cm {r['error_deg']:.0f}도 길 {r['driven']:.2f}m")

    def open(self):
        import cv2
        self.video, self.at, self.frame = cv2.VideoCapture(f'{self.path}.mkv'), -1, None
        self.shown = np.maximum.accumulate(np.where((t := np.loadtxt(f'{self.path}.times')) < 1e17, t, 0))

    def picture(self, elapsed, speed):
        import cv2
        from PIL import Image, ImageDraw
        now = min(self.start + elapsed, self.end + 1)
        want = min(int(np.searchsorted(self.shown, now)), len(self.shown) - 1)
        while self.at < want:
            ok, f = self.video.read()
            if not ok: break
            self.at, self.frame = self.at + 1, f
        im = self.frame.copy()
        px = lambda p: (np.asarray(p, float).reshape(-1, 2) - MID) * [PX, -PX] + [W / 2, H / 2]
        k = np.flatnonzero((self.t >= self.start) & (self.t <= now))
        if len(k) > 1: cv2.polylines(im, [np.round(px(self.xy[k[::3]]) * 8).astype(np.int32)], False, (224, 125, 37), 3, cv2.LINE_AA, 3)
        j = min(int(np.searchsorted(self.t, now)), len(self.t) - 1); c, s = math.cos(self.yaw[j]), math.sin(self.yaw[j])
        body = px(self.xy[j] + np.array([(-.205, -.16), (.125, -.16), (.125, .16), (-.205, .16), (0, 0), (.125, 0)]) @ [[c, s], [-s, c]])  # the footprint of nav2.yaml and its front
        cv2.polylines(im, [np.round(q * 8).astype(np.int32) for q in (body[[0, 1, 2, 3, 0]], body[4:])], False, (25, 25, 25), 2, cv2.LINE_AA, 3)
        i = int(np.searchsorted(self.planned, now, 'right')) - 1
        if i >= 0 and self.start <= now < self.end:
            for color, thick in (((60, 60, 60), 5), ((255, 255, 255), 2)): cv2.polylines(im, [np.round(px(self.plans[i]) * 8).astype(np.int32)], False, color, thick, cv2.LINE_AA, 3)  # the floor is light grey: white needs an edge
        im = Image.fromarray(cv2.cvtColor(im, cv2.COLOR_BGR2RGB)); d = ImageDraw.Draw(im)
        leg = next((i for i, r in enumerate(self.legs) if now <= r['ended']), len(self.legs))
        places = {}
        for i, g in enumerate(self.goals): places.setdefault(tuple(g[:2]), []).append(i)
        for (gx, gy), ids in places.items():
            past = [i for i in ids if i < leg]
            color = '#e08a00' if leg in ids else '#8a8a8a' if not past else '#1d8a4a' if self.legs[past[-1]]['status'] == 'ok' else '#d9363e'
            (x, y), a = px((gx, gy))[0], self.goals[ids[0]][2]
            tip = np.array([x + 44 * math.cos(a), y - 44 * math.sin(a)]); side = np.array([math.sin(a), math.cos(a)]) * 7; back = np.array([math.cos(a), -math.sin(a)]) * 12
            d.ellipse((x - 12, y - 12, x + 12, y + 12), outline=color, width=4); d.line((x, y, *tip), fill=color, width=4); d.polygon([tuple(tip + back), tuple(tip + side), tuple(tip - side)], fill=color)
            label = '·'.join(str(i + 1) for i in ids); dx = 34 if x < W / 2 else -34
            d.text((x + dx, y + 26), label, font=font(30, True), fill=color, anchor='mm', stroke_width=4, stroke_fill='white')
        page = Image.new('RGB', (W, H + 190), 'white'); page.paste(im, (0, 110)); d = ImageDraw.Draw(page)
        d.text((24, 32), self.title, font=font(34, True), fill='#191919', anchor='lm')
        d.text((24, 80), f'Gazebo 화면 녹화 · {speed:g}배속 · 파란 선: 지나온 길 · 흰 선: 지금의 전역 경로', font=font(22), fill='#555555', anchor='lm')
        over = now >= self.end
        what = '한 바퀴 끝' if over else ('이동', '제자리 회전', '멈춤')[self.state[min(np.searchsorted(self.t, now), len(self.t) - 1)]]
        d.text((W - 24, 32), f'{min(max(now - self.start, 0), self.end - self.start):.0f}초', font=font(38, True), fill='#191919', anchor='rm')
        d.text((W - 24, 80), what if over or now < self.start else f'{leg + 1}번으로 · {what}', font=font(24, True), fill='#555555', anchor='rm')
        for i in range(len(self.goals)):
            x = 24 + i * (W - 48) / len(self.goals)
            text, color = f'{i + 1}번 -', '#9a9a9a'
            if i < leg and i < len(self.legs):
                good = self.legs[i]['status'] == 'ok'
                text, color = f"{i + 1}번 {self.legs[i]['seconds']:.0f}초" + ('' if good else ' 실패'), '#1d8a4a' if good else '#d9363e'
            elif i == leg < len(self.legs) and now >= self.start: text, color = f"{i + 1}번 {now - self.legs[i]['began']:.0f}초", '#e08a00'
            d.text((x, H + 150), text, font=font(26, i <= leg), fill=color, anchor='lm')
        return np.array(page)


def font(size, bold=False, cache={}):
    from PIL import ImageFont
    return cache.setdefault((size, bold), None) or cache.update({(size, bold): ImageFont.truetype(f"/usr/share/fonts/opentype/noto/NotoSansCJK-{'Bold' if bold else 'Regular'}.ttc", size, index=1)}) or cache[size, bold]


def make(out, speed, *panels):
    drives = [Drive(*p.rsplit('=', 1)) for p in panels]
    [d.open() for d in drives]
    wide = W * len(drives) + 20 * (len(drives) - 1); scale = f'scale={1920 if len(drives) > 1 else W}:-2'
    video = subprocess.Popen(['ffmpeg', '-loglevel', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{wide}x{H + 190}', '-r', str(FPS), '-i', '-', '-vf', scale, '-c:v', 'libx264', '-crf', '21', '-pix_fmt', 'yuv420p', '-movflags', '+faststart', out], stdin=subprocess.PIPE)
    last = max(d.end - d.start for d in drives)
    for t in np.arange(-1, last + 3 * speed, speed / FPS):
        page = np.full((H + 190, wide, 3), 255, np.uint8)
        for i, d in enumerate(drives): page[:, i * (W + 20):i * (W + 20) + W] = d.picture(t, speed)
        video.stdin.write(page.tobytes())
    video.stdin.close(); assert video.wait() == 0


if __name__ == '__main__':
    what, *rest = sys.argv[1:]
    if what == 'record': record(*rest)
    elif what == 'make': make(rest[0], float(rest[1]), *rest[2:])
    else: [Drive('', s).facts() for s in rest]
