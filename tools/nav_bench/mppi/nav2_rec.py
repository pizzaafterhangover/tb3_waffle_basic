#!/usr/bin/env python3
"""On the Pi beside bringup and Nav2: records a bag and the CPU of every process until Ctrl+C.   python3 nav2_rec.py [NAME]
-> ~/nav2_rec/DATE_NAME/{bag,cpu.jsonl,nav2.yaml,navigate.xml}. Only listens, sends nothing to the robot. Read it with real.py on the PC."""
import json, os, re, shutil, signal, subprocess, sys, time
from pathlib import Path

TOPICS = '''/scan /scan_filtered /odom /tf /tf_static /map /amcl_pose /initialpose /goal_pose /plan /cmd_vel /cmd_vel_nav /cmd_vel_smoothed
/collision_monitor_state /local_costmap/costmap /global_costmap/costmap /rosout /navigate_to_pose/_action/status /follow_waypoints/_action/status'''.split()
TICK = os.sysconf('SC_CLK_TCK')


def number(path):
    try: return int(open(path).read())
    except (OSError, ValueError): return 0


def processes():
    out = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            stat = open(f'/proc/{pid}/stat').read().rsplit(')', 1)[1].split()
            args = open(f'/proc/{pid}/cmdline').read().split('\0')
        except (OSError, IndexError): continue
        name = os.path.basename(args[0])
        if name.startswith('python') and len(args) > 1: name = ' '.join(os.path.basename(a) for a in args[1:3])
        out[pid] = (name.strip()[:40] or 'kernel', (int(stat[11]) + int(stat[12])) / TICK)
    return out


def machine():
    v = list(map(int, open('/proc/stat').readline().split()[1:9]))
    return sum(v) - v[3] - v[4], sum(v)


def main():
    free = shutil.disk_usage(Path.home()).free / 1e9
    if free < 2: sys.exit(f'디스크가 {free:.1f} GB만 남아 기록하지 않습니다.')
    name = re.sub(r'\W+', '_', sys.argv[1]) if len(sys.argv) > 1 else 'drive'
    out = Path.home() / 'nav2_rec' / f"{time.strftime('%m%d_%H%M%S')}_{name}"
    out.mkdir(parents=True)
    for prefix in os.environ.get('AMENT_PREFIX_PATH', '').split(':'):  # the settings this drive was made with
        config = Path(prefix, 'share/tb3_nav2/config')
        if config.is_dir():
            for f in config.iterdir(): shutil.copy(f, out)
            break
    stop = []
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP): signal.signal(s, lambda *_: stop.append(1))
    # a new file every 60 s: when the battery dies, only the last piece is lost
    bag = subprocess.Popen(['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(out / 'bag'), '--max-bag-duration', '60', '--include-hidden-topics', '--topics', *TOPICS],
                           stdin=subprocess.DEVNULL, start_new_session=True)
    print(f"\n기록 중 (도메인 {os.environ.get('ROS_DOMAIN_ID', '0')}): {out}\n끝낼 때 Ctrl+C 한 번\n", flush=True)
    before, m0, t0 = processes(), machine(), time.time()
    with open(out / 'cpu.jsonl', 'w') as log:
        while not stop and bag.poll() is None:
            time.sleep(1)
            now, m1, t1 = processes(), machine(), time.time()
            use = {}
            for pid, (name, cpu) in now.items():
                if pid in before and before[pid][0] == name: use[name] = use.get(name, 0) + 100 * (cpu - before[pid][1]) / (t1 - t0)
            mem = dict(re.findall(r'(\w+):\s+(\d+)', open('/proc/meminfo').read()))
            log.write(json.dumps(dict(t=t1, all=100 * (m1[0] - m0[0]) / max(1, m1[1] - m0[1]), temp=number('/sys/class/thermal/thermal_zone0/temp') / 1000,
                                      mhz=number('/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq') // 1000, free_mb=int(mem['MemAvailable']) // 1024,
                                      use={k: round(v, 1) for k, v in use.items() if v > .4})) + '\n')
            log.flush()
            before, m0, t0 = now, m1, t1
    alone = bag.poll() is not None
    if not alone: os.killpg(bag.pid, signal.SIGINT)
    try: bag.wait(20)
    except subprocess.TimeoutExpired: os.killpg(bag.pid, signal.SIGKILL)
    subprocess.run(['ros2', 'bag', 'info', str(out / 'bag')])
    print('\n기록이 스스로 멈췄습니다. 위 오류를 확인하세요:' if alone else '\n저장했습니다:', out)


if __name__ == '__main__': main()
