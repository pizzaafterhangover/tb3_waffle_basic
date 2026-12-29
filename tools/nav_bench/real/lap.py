#!/usr/bin/env python3
"""실물 로봇을 경기장 한 바퀴(목표 14곳) 달리게 하고 결과를 CSV로 남깁니다. **로봇이 움직입니다.**

  python3 lap.py --check        움직이지 않고 준비 상태만 봅니다
  python3 lap.py --laps 3       출발점(0.26, 2.44, 동쪽)에서 3바퀴
  python3 lap.py --goals 3      앞의 목표 3곳까지만 (상자 시험)
  python3 lap.py --route my_route.yaml   route.py로 찍은 경로를 달립니다. 로봇은 어디에 있어도 됩니다
  python3 lap.py --place 0.26 2.44 0   로봇이 여기 있다고 알리고, 제자리에서 레이저로 맞춥니다 (방향은 rad)

목표 사이에 0.1초 쉽니다. 결과를 받자마자 다음 목표를 보내면 Nav2가 드물게 그 목표를 잊습니다.
실패하면 2초 기다렸다가 다시 보내고, 세 번 실패하면 멈춥니다. Ctrl+C는 목표를 취소합니다.
"""
import argparse
import csv
import math
import time

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_srvs.srv import Empty

START = (0.26, 2.44)  # home1 of arena/graph.yaml; the loop below is nw to west
LOOP = [(0.98, 2.44), (1.24, 3.055), (2.46, 3.055), (2.46, 2.59), (3.158, 2.59), (3.158, 1.531), (3.158, 0.621),
        (2.898, -0.007), (1.678, -0.007), (1.678, 0.471), (0.98, 0.471), (0.98, 1.53)]
GOAL_LIMIT, TRIES = 150, 3  # s; Nav2 itself tries again for about 65 s when something stands in the way


def goals():
    points = [*LOOP, LOOP[0], START]
    yaws = [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(points, points[1:])]
    return [(*p, y) for p, y in zip(points, [*yaws, yaws[-1]])]


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--laps', type=int, default=1)
    p.add_argument('--goals', type=int)
    p.add_argument('--route', type=argparse.FileType(encoding='utf-8'))
    p.add_argument('--check', action='store_true')
    p.add_argument('--place', type=float, nargs=3, metavar=('X', 'Y', 'YAW'))
    args = p.parse_args()
    route = yaml.safe_load(args.route)['goals'] if args.route else goals()
    rclpy.init()
    node, pose = rclpy.create_node('nav2_lap'), []
    node.create_subscription(PoseWithCovarianceStamped, '/amcl_pose', lambda m: pose.append(m.pose.pose),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    client = ActionClient(node, NavigateToPose, '/navigate_to_pose')

    def spin(done, seconds):
        end = time.monotonic() + seconds
        while not done() and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.05)
        return done()

    if not spin(client.server_is_ready, 15):
        raise SystemExit('Nav2가 아직 켜지지 않았습니다 (/navigate_to_pose 없음).')
    if not spin(lambda: pose, 10):
        raise SystemExit('AMCL의 위치가 없습니다. RViz의 2D Pose Estimate로 위치를 찍으세요.')

    def state():
        q = pose[-1]
        return q.position.x, q.position.y, 2 * math.atan2(q.orientation.z, q.orientation.w)
    if args.place:
        # Nav2 takes the pose of its parameters as exact, and a robot that stands gets no new guesses. So give it again with some doubt.
        x, y, yaw = args.place
        m = PoseWithCovarianceStamped()
        m.header.frame_id = 'map'
        m.pose.pose.position.x, m.pose.pose.position.y = x, y
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        m.pose.covariance[0] = m.pose.covariance[7] = 0.05 ** 2
        m.pose.covariance[35] = math.radians(8) ** 2
        pub, again = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1), node.create_client(Empty, '/request_nomotion_update')
        if not spin(lambda: pub.get_subscription_count() and again.service_is_ready(), 15):
            raise SystemExit('AMCL이 대답하지 않습니다.')
        pub.publish(m)
        spin(lambda: False, 1)
        for _ in range(10):  # each one compares a scan with the map and drops the guesses that do not fit
            spin(again.call_async(Empty.Request()).done, 2)
            spin(lambda: False, 0.3)
        x, y, yaw = state()
        return print(f'제자리에서 맞춘 위치: x {x:.2f}  y {y:.2f}  방향 {math.degrees(yaw):.1f}도')
    x, y, yaw = state()
    print(f'AMCL 위치: x {x:.2f}  y {y:.2f}  방향 {math.degrees(yaw):.0f}도')
    if not args.route and (math.hypot(x - START[0], y - START[1]) > 0.08 or abs(math.degrees(yaw)) > 10):
        raise SystemExit(f'출발점({START[0]}, {START[1]}, 0도)에서 8cm나 10도 넘게 벗어나 있습니다. 로봇을 다시 놓고 위치를 다시 찍으세요.')
    if args.check:
        return print('준비됐습니다. 로봇은 움직이지 않았습니다.')
    if input('로봇이 움직입니다. 주변을 비우고 정지 담당이 준비되면 go 를 입력하세요: ').strip() != 'go':
        return print('시작하지 않았습니다.')
    name = time.strftime('lap_%m%d_%H%M%S.csv')
    with open(name, 'w', newline='') as f:
        table = csv.writer(f)
        table.writerow(['lap', 'goal', 'try', 'result', 'seconds', 'amcl_error_cm'])
        for lap in range(1, args.laps + 1):
            for i, goal in enumerate(route[:args.goals], 1):
                for attempt in range(1, TRIES + 1):
                    time.sleep(0.1 if attempt == 1 else 2.0)
                    msg = NavigateToPose.Goal()
                    msg.pose.header.frame_id = 'map'
                    msg.pose.pose.position.x, msg.pose.pose.position.y = goal[:2]
                    msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(goal[2] / 2), math.cos(goal[2] / 2)
                    began, sent = time.monotonic(), client.send_goal_async(msg)
                    if not spin(sent.done, 10):
                        raise SystemExit('Nav2가 대답하지 않습니다.')
                    status = 'rejected'
                    if sent.result().accepted:
                        result = sent.result().get_result_async()
                        try:
                            finished = spin(result.done, GOAL_LIMIT)
                        except KeyboardInterrupt:
                            finished = False
                            status = 'stopped'
                        if finished:
                            reply = result.result()
                            status = 'ok' if reply.status == GoalStatus.STATUS_SUCCEEDED else f'error {reply.result.error_code}'
                        else:
                            status = status if status == 'stopped' else 'timeout'
                            spin(sent.result().cancel_goal_async().done, 5)
                    x, y, _ = state()
                    row = [lap, i, attempt, status, round(time.monotonic() - began, 1), round(100 * math.hypot(x - goal[0], y - goal[1]), 1)]
                    table.writerow(row)
                    f.flush()
                    print('바퀴 {} 목표 {:2d} 시도 {}  {}  {}초  AMCL 기준 {}cm'.format(*row), flush=True)
                    if status in ('ok', 'stopped'):
                        break
                if status != 'ok':
                    raise SystemExit(f'목표 {i}에서 멈췄습니다. 기록: {name}')
    print(f'모두 도착했습니다. 기록: {name}')


if __name__ == '__main__':
    main()
