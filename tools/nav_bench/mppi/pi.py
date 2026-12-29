"""On the Pi, called by lab.py --pi: starts nav2.launch.py from /tmp/mppi_test/prefix on a test domain, prints the CPU of every
node once a second and stops everything when its input closes (also when the connection breaks)."""
import os, select, signal, subprocess, sys, time
domain = sys.argv[1]
assert 80 <= int(domain) <= 95
peer = os.environ['SSH_CLIENT'].split()[0]
env = {**os.environ, 'ROS_DOMAIN_ID': domain, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'LOCALHOST', 'ROS_STATIC_PEERS': peer, 'RMW_IMPLEMENTATION': 'rmw_fastrtps_cpp', 'ROS_LOG_DIR': '/tmp/mppi_test/log'}
log = open('/tmp/mppi_test/nav2.log', 'w')
nav = subprocess.Popen(['bash', '-c', 'source /opt/ros/lyrical/setup.bash; for w in ~/workspaces/ros_ws ~/carto_ws ~/waffle_mpx; do [ -f $w/install/local_setup.bash ] && source $w/install/local_setup.bash; done; '
                        'export AMENT_PREFIX_PATH=/tmp/mppi_test/prefix:$AMENT_PREFIX_PATH; exec ros2 launch tb3_nav2 nav2.launch.py'], stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True, env=env)
TICK = os.sysconf('SC_CLK_TCK')


def nodes():
    out = {}
    for pid in filter(str.isdigit, os.listdir('/proc')):
        try:
            stat = open(f'/proc/{pid}/stat').read()
            rest = stat.rsplit(')', 1)[1].split()
            if int(rest[3]) == nav.pid:  # same session as the launch
                name = os.path.basename(open(f'/proc/{pid}/cmdline').read().split('\0')[0])
                out[pid] = (name, (int(rest[11]) + int(rest[12])) / TICK)
        except (OSError, IndexError):
            pass
    return out


def machine():
    v = list(map(int, open('/proc/stat').readline().split()[1:9]))
    return sum(v) - v[3] - v[4], sum(v)


def number(path):
    try: return int(open(path).read())
    except OSError: return 0


before, m0, t0 = nodes(), machine(), time.time()
try:
    while nav.poll() is None:
        if select.select([sys.stdin], [], [], 1.0)[0] and not sys.stdin.read(1):
            break
        now, m1, t1 = nodes(), machine(), time.time()
        use = {}
        for pid, (name, cpu) in now.items():
            if pid in before:
                use[name] = use.get(name, 0) + 100 * (cpu - before[pid][1]) / (t1 - t0)
        print(f'{t1:.1f}', f'all={100 * (m1[0] - m0[0]) / max(1, m1[1] - m0[1]):.1f}', f'temp={number("/sys/class/thermal/thermal_zone0/temp") / 1000:.0f}',
              f'mhz={number("/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq") // 1000}', *(f'{k}={v:.0f}' for k, v in sorted(use.items())), flush=True)
        before, m0, t0 = now, m1, t1
except BrokenPipeError:
    pass
finally:
    for sig, wait in ((signal.SIGINT, 12), (signal.SIGTERM, 5), (signal.SIGKILL, 3)):
        try:
            os.killpg(nav.pid, sig); nav.wait(wait); break
        except ProcessLookupError: break
        except subprocess.TimeoutExpired: pass
