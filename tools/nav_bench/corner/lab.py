#!/usr/bin/env python3
"""The kit's real Nav2 (nav_bench/real, unchanged code) with a stand-in robot on the map arena_real_1. No Gazebo, no real robot.

  python3 lab.py TEST VARIANT DOMAIN [SEED]      TEST: route | route36 | slit | slitbox | wallside | bays | newgoal | retry | replay      result: out/TEST_VARIANT_SEED.json

The robot here obeys every command, has 7 mm lidar noise and 2 % wheel error. No contact forces: only the clearance to the walls is measured.
Runs on this PC only (LOCALHOST, domains 80-91).
"""
import fcntl, json, math, os, shutil, signal, subprocess, sys, threading, time
from pathlib import Path

HERE = Path(__file__).resolve().parent
TEST, VARIANT, DOMAIN = sys.argv[1], sys.argv[2], int(sys.argv[3])
SEED = int(sys.argv[4]) if len(sys.argv) > 4 else 0
assert 80 <= DOMAIN <= 91, 'domains 80-91 only: 33 and 67-70 are robots'
os.environ.update(ROS_DOMAIN_ID=str(DOMAIN), ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', RMW_IMPLEMENTATION='rmw_fastrtps_cpp')
os.environ.pop('ROS_STATIC_PEERS', None)
LOCK = open(f'/tmp/corner_lab_{DOMAIN}', 'w'); fcntl.flock(LOCK, fcntl.LOCK_EX)  # a second test on this domain waits
import numpy as np
import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped, TwistStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import ClearEntireCostmap
from nav_msgs.msg import Odometry
from PIL import Image
from rclpy.action import ActionClient
from rclpy.qos import qos_profile_sensor_data
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import LaserScan
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

REAR = '''SCAN_FILTER = {'filter1': {'name': 'rear', 'type': 'laser_filters/LaserScanAngularBoundsFilterInPlace', 'params': {'lower_angle': 2.41, 'upper_angle': 3.56}},
               '''  # 138-204 deg
GOAL_UPDATED = '''<root BTCPP_format="4" main_tree_to_execute="Segment">
  <BehaviorTree ID="Segment">
    <PipelineSequence name="PlanAgainOnlyForANewGoal">
      <GoalUpdatedController>
        PLAN
      </GoalUpdatedController>
      FOLLOW
    </PipelineSequence>
  </BehaviorTree>
</root>
'''


def tree_new_goal(text):
    """The same two blocks of tree.xml, but the planning block runs again when a new goal arrives."""
    cut = lambda name: text[text.index(f'<RecoveryNode', text.index(name) - 60):].split('</RecoveryNode>')[0] + '</RecoveryNode>'
    return GOAL_UPDATED.replace('PLAN', cut('name="PlanWithRetries"')).replace('FOLLOW', cut('name="FollowWithRetries"'))


def make_kit(folder):
    shutil.copytree(HERE / 'kit_1643', folder, dirs_exist_ok=True)  # snapshot, the main session edits the original
    f = folder / 'nav2.yaml'
    p = yaml.safe_load(f.read_text())
    follow = p['controller_server']['ros__parameters']
    local, glob = p['local_costmap']['local_costmap']['ros__parameters'], p['global_costmap']['global_costmap']['ros__parameters']
    for part in VARIANT.split('+'):
        if part == 'now': pass
        elif part in ('kit29', 'spinfirst'):  # the kit that drove on the robot at 17:32-17:44; spinfirst: try to turn, left then right, before backing out
            [shutil.copy(HERE / 'kit_1729' / n, folder / n) for n in ('nav2.yaml', 'nav2.launch.py', 'tree.xml')]; p = yaml.safe_load(f.read_text()); t = folder / 'tree.xml'; mark = '<Fallback name="BackOut">\n'; assert mark in t.read_text()
            if part == 'spinfirst': t.write_text(t.read_text().replace(mark, mark + ''.join(f'              <Spin spin_dist="{a}" time_allowance="6.0"/>\n' for a in (1.9, -1.9))))
        elif part == 'inf03': local['inflation_layer']['inflation_radius'] = glob['inflation_layer']['inflation_radius'] = 0.3
        elif part == 'pad5': glob['footprint_padding'] = 0.05
        elif part == 'local0': local['footprint_padding'] = 0.0
        elif part == 'tol25': follow['general_goal_checker']['xy_goal_tolerance'] = 0.025
        elif part == 'fix': [shutil.copy(HERE / 'fix' / n, folder / n) for n in ('nav2.launch.py', 'tree.xml')]  # the proposed files themselves
        elif part == 'rear':
            launch = folder / 'nav2.launch.py'
            launch.write_text(launch.read_text().replace("SCAN_FILTER = {'filter1'", REAR + "'filter2'"))
        elif part == 'clear':
            t = folder / 'tree.xml'; mark = '          <ForceSuccess>\n            <Sequence>\n              <ComputePathToPose'; assert mark in t.read_text()
            t.write_text(t.read_text().replace(mark, '          <ForceSuccess><ClearEntireCostmap service_name="local_costmap/clear_entirely_local_costmap"/></ForceSuccess>\n' + mark))
        elif part == 'search': follow['PathHandler']['max_robot_pose_search_dist'] = 100.0
        elif part == 'oldtree': shutil.copy(HERE.parent / 'trees/wait.xml', folder / 'tree.xml')  # used on the robot until 16:43
        elif part == 'tree': (folder / 'tree.xml').write_text(tree_new_goal((folder / 'tree.xml').read_text()))
        else: raise SystemExit(f'unknown variant {part}')
    f.write_text(yaml.safe_dump(p, sort_keys=False))


MAP = Path('~/maps/arena_real_1.yaml').expanduser()
info = yaml.safe_load(MAP.read_text())
RES, (OX, OY, _) = info['resolution'], info['origin']
WALL = np.flipud(np.array(Image.open(MAP.parent / info['image']).convert('L'))) < 90
BEAMS, STEP = 400, np.arange(0.02, 3.5, RES / 2)
BODY = np.array([[x, y] for x in np.linspace(-.205, .125, 12) for y in (-.16, .16)] + [[x, y] for x in (-.205, .125) for y in np.linspace(-.16, .16, 12)])


class World:
    def __init__(self, node, x, y, yaw):
        self.n, self.rng = node, np.random.default_rng(SEED)
        self.true, self.odom, self.cmd, self.at = [x, y, yaw], [0.0, 0.0, 0.0], (0.0, 0.0), 0.0
        self.boxed(None)
        self.closest, self.tick, self.track = 9.0, 0, []
        self.scan = node.create_publisher(LaserScan, '/scan', qos_profile_sensor_data)
        self.od = node.create_publisher(Odometry, '/odom', 10)
        self.tf, fixed = TransformBroadcaster(node), StaticTransformBroadcaster(node)
        self.static = fixed
        fixed.sendTransform([self.link('base_footprint', 'base_link', 0, 0, .01, 0), self.link('base_link', 'base_scan', -.024, 0, .122, 0)])
        node.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 10)
        self.last = time.monotonic()
        node.create_timer(.02, self.step)

    def boxed(self, box):  # x, y, half side
        wall = WALL.copy()
        if box:
            x, y, r = box
            wall[int((y - r - OY) / RES):int((y + r - OY) / RES) + 1, int((x - r - OX) / RES):int((x + r - OX) / RES) + 1] = True
        self.wall, self.dist = wall, distance_transform_edt(~wall) * RES

    def link(self, parent, child, x, y, z, yaw):
        t = TransformStamped(child_frame_id=child)
        t.header.frame_id, t.header.stamp = parent, self.n.get_clock().now().to_msg()
        t.transform.translation.x, t.transform.translation.y, t.transform.translation.z = float(x), float(y), float(z)
        t.transform.rotation.z, t.transform.rotation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        return t

    def on_cmd(self, m):
        self.cmd, self.at = (m.twist.linear.x, m.twist.angular.z), time.monotonic()

    def at_cells(self, grid, x, y):
        return grid[((y - OY) / RES).astype(int).clip(0, grid.shape[0] - 1), ((x - OX) / RES).astype(int).clip(0, grid.shape[1] - 1)]

    def clearance(self):
        x, y, t = self.true
        c, s = math.cos(t), math.sin(t)
        return float(self.at_cells(self.dist, x + BODY[:, 0] * c - BODY[:, 1] * s, y + BODY[:, 0] * s + BODY[:, 1] * c).min())

    def step(self):
        now = time.monotonic(); dt, self.last = min(now - self.last, .1), now
        v, w = self.cmd if now - self.at < .5 else (0.0, 0.0)
        for pose, ev, ew in ((self.true, 1, 1), (self.odom, 1 + .02 * self.wheel[0], 1 + .02 * self.wheel[1])):
            pose[0] += v * ev * dt * math.cos(pose[2]); pose[1] += v * ev * dt * math.sin(pose[2]); pose[2] += w * ew * dt
        self.closest = min(self.closest, self.clearance())
        self.tick += 1
        self.tf.sendTransform(self.link('odom', 'base_footprint', *self.odom[:2], 0, self.odom[2]))
        o = Odometry(child_frame_id='base_footprint'); o.header.frame_id, o.header.stamp = 'odom', self.n.get_clock().now().to_msg()
        o.pose.pose.position.x, o.pose.pose.position.y = self.odom[:2]
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = math.sin(self.odom[2] / 2), math.cos(self.odom[2] / 2)
        o.twist.twist.linear.x, o.twist.twist.angular.z = v, w
        self.od.publish(o)
        if self.tick % 5 == 0:
            self.track.append([round(q, 3) for q in self.true])
            a = np.arange(BEAMS) * 2 * math.pi / BEAMS; x, y, t = self.true
            lx, ly = x - .024 * math.cos(t), y - .024 * math.sin(t)
            hit = self.at_cells(self.wall, lx + np.outer(np.cos(a + t), STEP), ly + np.outer(np.sin(a + t), STEP))
            r = np.where(hit.any(1), STEP[hit.argmax(1)] + self.rng.normal(0, .007, BEAMS), 0.0)
            r[(a > math.radians(141)) & (a < math.radians(202))] = .04  # the folded arm, as seen in look_gap.npz
            if TEST.startswith('slit'):  # some beams pass between the parts of the arm; a few end up between arm and wall (stops/1651*.npz)
                k = (a > math.radians(190.5)) & (a < math.radians(195)); full = np.where(hit.any(1), STEP[hit.argmax(1)], 0.0); u = self.rng.random(BEAMS)
                r[k] = np.where(u < .85, .04, np.where(u < .97, full, np.maximum(full, .13) * (.5 + .5 * self.rng.random(BEAMS))))[k]
            m = LaserScan(angle_min=0.0, angle_increment=2 * math.pi / BEAMS, range_min=.05, range_max=12.0, ranges=r.tolist())
            m.header.frame_id, m.header.stamp = 'base_scan', o.header.stamp
            self.scan.publish(m)

    wheel = (0.0, 0.0)


class Lab:
    def __init__(self, start):
        rclpy.init()
        self.node = rclpy.create_node('lab')
        self.world = World(self.node, *start)
        self.world.wheel = self.world.rng.normal(0, 1, 2)
        self.nav = ActionClient(self.node, NavigateToPose, 'navigate_to_pose')
        self.initial = self.node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        self.clear = [self.node.create_client(ClearEntireCostmap, f'/{c}_costmap/clear_entirely_{c}_costmap') for c in ('local', 'global')]
        threading.Thread(target=rclpy.spin, args=(self.node,), daemon=True).start()
        self.kit = Path(os.environ.get('LAB_TMP', '/tmp')) / f'kit_{TEST}_{VARIANT}_{SEED}'
        make_kit(self.kit)
        self.log = self.kit / 'nav2.log'
        for attempt in range(4):
            with open(self.log, 'w') as out:
                self.nav2 = subprocess.Popen(['ros2', 'launch', str(self.kit / 'nav2.launch.py'), f'map:={MAP}', 'pose:=%f %f %f' % start],
                                             stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
            until = time.time() + 40
            while time.time() < until and 'Managed nodes are active' not in self.log.read_text(errors='replace'): time.sleep(.5)
            if time.time() < until: break
            self.stop()
        else: raise SystemExit('Nav2 did not start')
        time.sleep(3)

    def stop(self):
        os.killpg(self.nav2.pid, signal.SIGINT)
        try: self.nav2.wait(15)
        except subprocess.TimeoutExpired: os.killpg(self.nav2.pid, signal.SIGTERM); self.nav2.wait(10)

    def place(self, x, y, yaw):
        w = self.world; w.true[:] = [x, y, yaw]
        m = PoseWithCovarianceStamped(); m.header.frame_id, m.header.stamp = 'map', self.node.get_clock().now().to_msg()
        e = w.rng.normal(0, 1, 3) * (.03, .03, math.radians(1.5))
        m.pose.pose.position.x, m.pose.pose.position.y = x + e[0], y + e[1]
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin((yaw + e[2]) / 2), math.cos((yaw + e[2]) / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = .0025; m.pose.covariance[35] = .003
        self.initial.publish(m); time.sleep(1.5)
        for c in self.clear: c.call_async(ClearEntireCostmap.Request())
        time.sleep(2.0); w.closest = 9.0

    def send(self, x, y, yaw):
        g = NavigateToPose.Goal(); g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(x), float(y)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        f = self.nav.send_goal_async(g)
        while not f.done(): time.sleep(.02)
        self.handle = f.result(); return self.handle.get_result_async()

    def wait(self, result, limit):
        """Status, seconds, and the true distance the caller can judge by itself. A drive still going at the limit is cancelled."""
        t = time.time()
        while not result.done() and time.time() - t < limit: time.sleep(.05)
        if result.done(): return {GoalStatus.STATUS_SUCCEEDED: 'succeeded', GoalStatus.STATUS_ABORTED: 'failed'}.get(result.result().status, 'other'), round(time.time() - t, 1)
        self.handle.cancel_goal_async(); time.sleep(1.0); return 'not in time', limit

    def wait_only(self, result, limit):
        t = time.time()
        while not result.done() and time.time() - t < limit: time.sleep(.05)
        return result.done()

    def off(self, x, y): return round(math.dist(self.world.true[:2], (x, y)), 3)
    def lines(self, text): return self.log.read_text(errors='replace').count(text)
    def stops(self): return {k: self.lines(v) for k, v in dict(collision='detected collision ahead', given_up='Controller patience exceeded', zero='Resulting plan has 0 poses', empty='path to follow is empty', noplan='Failed to create plan with').items()}


BAYS = {1: (-.425, .25, 3.329, -1), 3: (-.45, .25, 1.454, -1), 4: (1.075, 1.75, 1.504, 1), 5: (1.80, 2.475, 1.429, -1), 6: (3.275, 3.975, 1.466, 1), 8: (3.25, 3.93, -.396, 1)}


def bays(lab):
    """The four corners of my_route.yaml: drive in, turn round inside (the goal looks out, as the user clicked it), drive out."""
    out = []
    for depth in (.30, .35, .40):
        for bay in (8, 6, 1, 3):
            x0, x1, back, s = BAYS[bay]; x, outward = (x0 + x1) / 2, s * math.pi / 2
            lab.place(x, back + s * .95, -outward); before = lab.stops()
            into = lab.wait(lab.send(x, back + s * depth, outward), 40); stood = abs(lab.world.true[1] - back); near = lab.world.closest
            mid = lab.stops(); lab.world.closest = 9.0; time.sleep(.3)
            leave = lab.wait(lab.send(x, back + s * 1.15, outward), 30); end = abs(lab.world.true[1] - back); after = lab.stops()
            out.append(dict(bay=bay, depth=depth, into=into, stood=round(stood, 3), leave=leave, out=end > .75, closest_in=round(near, 3), closest_out=round(lab.world.closest, 3),
                            stops_in={k: mid[k] - before[k] for k in mid}, stops_out={k: after[k] - mid[k] for k in mid})); print(out[-1], flush=True)
    return out


def route(lab, file='my_route.yaml'):
    """The user's own route through the four corners, goal after goal as lap.py sends it."""
    points, out = yaml.safe_load((HERE.parent / 'real' / file).read_text())['goals'], []
    lab.place(*points[0])
    for i, goal in enumerate(points[1:], 2):
        before = lab.stops(); lab.world.closest = 9.0; end = lab.wait(lab.send(*goal), 110); after = lab.stops()
        out.append(dict(goal=i, result=end, off=lab.off(*goal[:2]), at=[round(q, 2) for q in lab.world.true], closest=round(lab.world.closest, 3), stops={k: after[k] - before[k] for k in after})); print(out[-1], flush=True)
        time.sleep(.3)
    out.append(dict(track=lab.world.track)); return out


def slit(lab):
    """In and out of the four corners as in my_route_36.yaml, with the false beams of the arm."""
    out = []
    for again in range(2):
        for bay, (x, y, yaw) in {8: (3.60, -.03, 1.585), 6: (3.63, 1.83, 1.553), 1: (-.092, 2.984, -1.551), 3: (-.095, 1.09, -1.576)}.items():
            lab.place(x + (.05 if bay in (1, 3) else -.05), BAYS[bay][2] + BAYS[bay][3] * 1.0, yaw + math.pi); before = lab.stops(); lab.world.closest = 9.0
            into = lab.wait(lab.send(x, y, yaw), 60); mid = lab.stops(); time.sleep(.3)
            leave = lab.wait(lab.send(x, BAYS[bay][2] + BAYS[bay][3] * 1.15, yaw), 40); after = lab.stops()
            out.append(dict(bay=bay, into=into, leave=leave, out=abs(lab.world.true[1] - BAYS[bay][2]) > .75, closest=round(lab.world.closest, 3), stops_in={k: mid[k] - before[k] for k in mid}, stops_out={k: after[k] - mid[k] for k in mid})); print(out[-1], flush=True)
    return out


def slitbox(lab):
    """A real box next to or behind the robot, then a turn on the spot that would hit it. Is it refused, does the body stay clear, and is the robot free once the box is gone?"""
    w, out = lab.world, []

    def carry(forward, turn):  # move body and wheels' count alike, as if driven, whatever Nav2 thinks
        for _ in range(50):
            for p in (w.true, w.odom): p[2] += turn / 50; p[0] += forward / 50 * math.cos(p[2]); p[1] += forward / 50 * math.sin(p[2])
            time.sleep(.04)

    x, y = .62, .60
    for case in ('beside, seen', 'behind, seen before', 'behind, never seen'):
        w.boxed(None); lab.place(x, y, 0.0)
        if case == 'beside, seen': w.boxed((x - .03, y + .27, .05)); goal = -math.pi / 2
        elif case == 'behind, seen before':  # looks at the box from 0.5 m, turns round, ends up with its back 3 cm from it
            w.boxed((x + .62, y, .05)); time.sleep(2); carry(0, math.pi); carry(-.33, 0); goal = -math.pi / 2
        else: w.boxed((x - .29, y, .05)); goal = math.pi / 2
        time.sleep(1.5); gap = w.clearance(); w.closest = 9.0; before = lab.stops(); yaw = w.true[2]; result = lab.send(w.true[0], w.true[1], goal)
        first = lab.wait_only(result, 12); turned = abs(math.degrees(math.remainder(w.true[2] - yaw, math.tau))); near = w.closest; mid = lab.stops()
        w.boxed(None); then = lab.wait(result, 45) if not result.done() else 'was already done'
        out.append(dict(case=case, gap_at_start=round(gap, 3), done_with_box=first, turned_with_box=round(turned), closest_to_box=round(near, 3), refused=mid['collision'] - before['collision'], after_box_gone=then)); print(out[-1], flush=True)
    return out


def wallside(lab):
    """17:42:45 on the real robot: stands 25 cm from the wall on its right, 15 deg into the left turn (17:42:46), and shall leave. The short way round is shut, the long way is free."""
    lab.place(float(os.environ.get("WALL_X", 2.21)), 1.08, 1.84); t0 = len(lab.world.track); before = lab.stops(); end = lab.wait(lab.send(3.57, -.07, math.pi / 2), 55); after = lab.stops()
    out = [dict(result=end, off=lab.off(3.57, -.07), left_the_bay=lab.world.true[1] < .7 or lab.world.true[0] > 2.7, closest=round(lab.world.closest, 3), stops={k: after[k] - before[k] for k in after})]; print(out[-1], flush=True)
    return out + [dict(track=lab.world.track[t0:])]


def route36(lab): return route(lab, 'my_route_36.yaml')


def newgoal(lab):
    """A second goal while the first one is still being driven, as at 15:05, 15:12, 16:20 on the real robot."""
    out = []
    for first, second in (((2.74, 1.87, -1.57), (.01, 1.00, 1.57)), ((.71, 2.57, 1.57), (3.60, 2.80, 0.0)), ((2.57, .37, 0.0), (.37, 2.35, 1.57))):
        lab.place(.55, 2.36, 0.0) if first[1] > 1.8 and first[0] > 1 else lab.place(1.24, .38, 3.14) if first[0] < 1 else lab.place(-.08, .04, 0.0)
        lab.send(*first); time.sleep(6); before = lab.stops()
        end = lab.wait(lab.send(*second), 75); after = lab.stops()
        out.append(dict(first=first, second=second, result=end, from_first=lab.off(*first[:2]), from_second=lab.off(*second[:2]), stops={k: after[k] - before[k] for k in after})); print(out[-1], flush=True)
    return out


def retry(lab):
    """A box shuts the way far from the start and is taken away 20 s after the robot stopped, as at 15:06 and 15:13."""
    out = []
    for start, goal, box in (((2.72, 1.89, -1.57), (-.06, 1.00, 1.57), (.30, .45, .14)), ((2.61, 2.17, -1.57), (.37, 2.21, 1.57), (.66, 1.95, .14)), ((.16, .15, 0.0), (3.25, 2.63, 1.57), (2.87, 1.95, .14))):
        lab.place(*start); before = lab.stops(); result = lab.send(*goal); t = time.time()
        time.sleep(5); lab.world.boxed(box)
        while lab.stops()['given_up'] == before['given_up'] and time.time() - t < 60 and not result.done(): time.sleep(.2)
        stopped = [round(q, 2) for q in lab.world.true]; time.sleep(20); lab.world.boxed(None); end = lab.wait(result, 60); after = lab.stops()
        out.append(dict(start=start, goal=goal, stopped=stopped, result=end, from_goal=lab.off(*goal[:2]), stops={k: after[k] - before[k] for k in after})); print(out[-1], flush=True)
    return out


def replay(lab):
    """The real goals that stopped with 'collision ahead', on the clean map: does the robot stop there by itself?"""
    out = []
    for name, start, goal in REAL:
        for turn in (0, 1.57, 3.14, -1.57):
            lab.place(*start, turn); before = lab.stops(); end = lab.wait(lab.send(*goal), 60); after = lab.stops()
            out.append(dict(name=name, heading=turn, result=end, from_goal=lab.off(*goal[:2]), closest=round(lab.world.closest, 3), at=[round(q, 2) for q in lab.world.true], stops={k: after[k] - before[k] for k in after})); print(out[-1], flush=True)
    return out


REAL = [('15:15:16', (-.08, 1.86), (.61, 1.22)), ('15:17:18', (2.82, 1.79), (3.72, 1.04)), ('15:17:32', (2.88, 1.40), (2.87, 2.82)), ('15:18:57', (1.61, 3.07), (1.00, 3.03)),
        ('15:24:38', (.05, .14), (3.46, .92)), ('15:24:49', (.04, .15), (.36, .30)), ('16:16:10', (.16, .15), (1.01, 2.73)), ('16:19:14', (2.97, 1.26), (.67, 1.69)), ('16:21:02', (.70, 2.54), (-.03, .83)), ('15:26:16', (3.00, .79), (.66, 1.39))]
if __name__ == '__main__':
    if TEST == 'replay' and SEED: REAL = REAL[(SEED - 1) * 2:SEED * 2]  # seeds 1-5 share the list
    lab = Lab((.55, 1.0, 0.0))
    try:
        result = globals()[TEST](lab)
        (HERE / 'out').mkdir(exist_ok=True)
        (HERE / 'out' / f'{TEST}_{VARIANT}_{SEED}.json').write_text(json.dumps(result, indent=0))
    finally:
        lab.stop()
    os._exit(0)
