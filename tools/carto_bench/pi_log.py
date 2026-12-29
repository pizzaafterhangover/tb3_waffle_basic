#!/usr/bin/env python3
"""Pi에서 켜 두면 Cartographer(online_node)가 켜질 때마다 CPU, 온도, 메모리를 1초마다 기록합니다. 읽기만 합니다.

  python3 pi_log.py [기록 폴더]     기본 폴더는 ~/carto_logs, 끄기는 Ctrl+C 또는 재부팅
CPU는 모두 Pi 전체(코어 4개 = 100 %) 기준입니다. Cartographer가 꺼지면 같은 이름의 .txt에 요약을 씁니다.
"""
import csv
import os
import sys
import time
from pathlib import Path

NAMES = {'online_node': 'cartographer', 'cartographer_occupancy_grid_node': 'map', 'ros2_control_node': 'wheels_arm',
         'single_coin_d4_node': 'lidar', 'realsense2_camera_node': 'camera'}
FIELDS = ['time', 'whole_pi', *NAMES.values(), 'temp_c', 'mhz', 'mem_free_mb']


def number(path, scale):
    return round(int(Path(path).read_text()) / scale, 1)


def ticks():
    """Total and idle ticks of the machine, and the ticks of every program in NAMES that runs."""
    total = list(map(int, Path('/proc/stat').read_text().split('\n')[0].split()[1:9]))
    used = {}
    for p in filter(str.isdigit, os.listdir('/proc')):
        try:
            name = os.path.basename(Path(f'/proc/{p}/cmdline').read_text().split('\0')[0])
            if name in NAMES:
                f = Path(f'/proc/{p}/stat').read_text().rsplit(')', 1)[1].split()
                used[NAMES[name]] = used.get(NAMES[name], 0) + int(f[11]) + int(f[12])
        except OSError:
            pass  # the program ended while we read it
    return sum(total), total[3] + total[4], used


def summary(rows):
    lines = [f'{len(rows)} s recorded from {rows[0]["time"]} to {rows[-1]["time"]}, CPU in % of the whole Pi']
    for key in ('whole_pi', *NAMES.values()):
        v = [r[key] for r in rows]
        minute = max(sum(v[i:i + 60]) / len(v[i:i + 60]) for i in range(max(1, len(v) - 59)))
        lines.append(f'{key:13} mean {sum(v) / len(v):5.1f}  worst minute {minute:5.1f}  worst second {max(v):5.1f}')
    lines.append(f'temperature max {max(r["temp_c"] for r in rows)} C, clock min {min(r["mhz"] for r in rows):.0f} MHz, '
                 f'free memory min {min(r["mem_free_mb"] for r in rows):.0f} MB')
    return '\n'.join(lines)


def record(folder):
    path, rows, before = folder / time.strftime('%m%d_%H%M%S.csv'), [], ticks()
    with open(path, 'w', newline='') as f:
        out = csv.DictWriter(f, FIELDS)
        out.writeheader()
        while True:
            time.sleep(1)
            now = ticks()
            if 'cartographer' not in now[2]:
                break
            span = now[0] - before[0]
            row = {'time': time.strftime('%T'), 'whole_pi': round(100 * (1 - (now[1] - before[1]) / span), 1)}
            row |= {n: round(100 * max(0, now[2].get(n, 0) - before[2].get(n, now[2].get(n, 0))) / span, 1) for n in NAMES.values()}
            row |= {'temp_c': number('/sys/class/thermal/thermal_zone0/temp', 1000),
                    'mhz': number('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq', 1000),
                    'mem_free_mb': int(Path('/proc/meminfo').read_text().split('MemAvailable:')[1].split()[0]) // 1024}
            out.writerow(row)
            f.flush()  # keep every second if the battery is switched off
            rows.append(row)
            before = now
    if rows:
        path.with_suffix('.txt').write_text(summary(rows) + '\n')
        print(path, summary(rows), sep='\n', flush=True)


if __name__ == '__main__':
    folder = Path(sys.argv[1] if len(sys.argv) > 1 else '~/carto_logs').expanduser()
    folder.mkdir(parents=True, exist_ok=True)
    while True:
        if 'cartographer' in ticks()[2]:
            record(folder)
        time.sleep(2)
