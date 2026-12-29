"""startup.py ID DELAY BUFFER N DOMAIN CORES OUT: starts Nav2 N times (wall clock, fixed transforms, no world) and notes whether it became active.
DELAY: seconds the lifecycle manager starts after the servers. BUFFER: unused, 0."""
import json, os, re, signal, socket, subprocess, sys, time
ident, delay, buffer, n, domain, cores, out = sys.argv[1:8]
assert domain in ('92', '93', '94', '95')
RANGE = os.environ.get('NAV_RANGE', 'LOCALHOST')
# SUBNET is what the robot uses; only inside a private network, so no other computer sees these nodes
assert RANGE == 'LOCALHOST' or [n for _, n in socket.if_nameindex()] == ['lo']
T = os.path.dirname(os.path.abspath(__file__)); R = os.path.dirname(T)
env = {**os.environ, 'ROS_DOMAIN_ID': domain, 'ROS_AUTOMATIC_DISCOVERY_RANGE': RANGE, 'ROS_LOG_DIR': f'{T}/roslog'}
os.sched_setaffinity(0, {int(c) for c in cores.split(',')})
os.environ.update(env)
import rclpy
from std_srvs.srv import Trigger
drops = lambda: int(open('/proc/net/snmp').read().split('Udp:')[2].split()[4])
def start(cmd, log):
    return subprocess.Popen(cmd, stdout=log, stderr=log, stdin=subprocess.DEVNULL, start_new_session=True, env=env)
def stop(p, first=signal.SIGINT):
    for sig, wait in ((first, 8), (signal.SIGKILL, 5)):
        try:
            os.killpg(p.pid, sig); p.wait(wait)
        except (ProcessLookupError, subprocess.TimeoutExpired):
            pass
rclpy.init(); node = rclpy.create_node(f'startup_probe_{domain}')
with open(os.devnull, 'w') as null:
    tf = [start(['ros2', 'run', 'tf2_ros', 'static_transform_publisher', '--frame-id', a, '--child-frame-id', b], null) for a, b in (('map', 'odom'), ('odom', 'base_link'))]
    for i in range(int(n)):
        name = f'{T}/startup_{RANGE}_{ident}_{delay}_{domain}_{i}_{int(time.time())}.log'; log = open(name, 'w'); d0, t0 = drops(), time.monotonic()
        launch = start(['ros2', 'launch', f'{R}/stack.launch.py', f'config:={R}/configs/{ident}', f'lua:={T}/none.lua', 'sim_time:=false', f'manager_delay:={delay}'], log)
        client = node.create_client(Trigger, '/lifecycle_manager_nav2/is_active'); ok = False
        while time.monotonic() - t0 < 25 + float(delay) and not ok:
            if client.wait_for_service(0.5):
                f = client.call_async(Trigger.Request()); rclpy.spin_until_future_complete(node, f, timeout_sec=1)
                ok = bool(f.done() and f.result().success)
            text = open(name, errors='ignore').read()
            if 'Aborting bringup' in text or 'failed to send response to' in text and time.monotonic() - t0 > 12 + float(delay):
                break
            time.sleep(0.2)
        took = time.monotonic() - t0; d1 = drops(); node.destroy_client(client); stop(launch); log.close()
        text = re.sub(r'\x1b\[[0-9;]*m', '', open(name, errors='ignore').read())
        why = 'ok' if ok else 'answer lost' if 'failed to send response' in text else 'bond' if 'by bond' in text else 'server not available' if 'not available' in text else 'other'
        if ok and 'failed to send response' in text: why = 'ok, but an answer was lost'
        with open(out, 'a') as f:
            f.write(json.dumps({'range': RANGE, 'log': os.path.basename(name), 'id': ident, 'delay': delay, 'buffer': buffer, 'domain': domain, 'i': i, 'result': why, 'seconds': round(took, 1), 'udp_drops': d1 - d0}) + '\n')
        if why == 'ok': os.remove(name)
    for p in tf: stop(p)
os._exit(0)
