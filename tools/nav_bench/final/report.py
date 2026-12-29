"""Tables and figures of REPORT.md, straight from the result files. Run in nav_bench: python3 final/report.py [BASE FINAL]

Writes final/settings.md (every value ever tried, with its verdict), final/statistics.md, final/drives.png, final/cost_quality.png
final/tracks_*.png (the tracks of every setting that was driven) final/cpu_*.png (the CPU of every setting),
final/amcl_values.png (the AMCL values on two recorded drives) final/candidates.png (every run of the main candidates)
final/core.png (the update rate of the global map and the goal tolerance),
final/startup.png (how often Nav2 did not start) final/margin.png (a wall margin of 5 cm next to 10 cm),
final/amcl_heading.png (the heading error of 25 AMCL settings on eight recorded drives)
and final/recovery.png (a wrong heading and a box on the way: does the robot get out of it by itself).
"""
import collections
import glob
import json
import re
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib import font_manager  # noqa: E402
from scipy.stats import beta  # noqa: E402

OUT = Path(__file__).resolve().parent
ROOT = OUT.parent
sys.path[:0] = [str(ROOT), str(ROOT.parent / 'src/lessons/19-open-rmf')]
from arena_map import wall_boxes  # noqa: E402
BASE, FINAL = sys.argv[1:3] if len(sys.argv) > 2 else ('A0', 'A8')
FOLDERS = {'results_G_S15_P100_N120': 'SLAM 1', 'results_T3_S30': 'SLAM 2', 'results_W10_box60': 'SLAM 3', 'results': 'SLAM 3'}
OK, NO, SAME = '**채택**. ', '탈락. ', '미채택. '

runs = collections.defaultdict(list)  # (id, folder, kind) -> [(stack, drive)]
for folder in FOLDERS:
    for path in sorted(glob.glob(f'{ROOT}/{folder}/*.stack.json')):
        stack, name = json.load(open(path)), path[:-len('.stack.json')]
        found = re.fullmatch(re.escape(stack['id']) + r'_([RWPL])_(?:([a-z]+)_)?[rs]\d+(?:_(\w+))?', Path(name).name)
        if not found or found[3] in ('t', 'tool'):  # a trial of the tools
            continue
        drive = json.load(open(name + '.drive.json')) if Path(name + '.drive.json').exists() else None
        kind = found[1] if found[1] in 'RW' else found[1] + '-' + found[2] + (f'-{found[3]}' if found[3] else '')
        runs[stack['id'], folder, kind].append((stack, drive, name))


def drives(name, folder, *kinds):
    return [d for kind in kinds for _, d, _ in runs[name, folder, kind] if d]


def cells(name, folder):
    """What the runs of one setting measured, as table cells."""
    lane, box = drives(name, folder, 'P-forward', 'L-forward'), drives(name, folder, 'P-box')
    push, hold, wait, kick = (drives(name, folder, kind) for kind in ('P-box-push', 'P-box-hold', 'P-box-wait2', 'P-forward-kick'))
    done = lambda part: f"{sum(d['goals_reached'] == d['goals'] for d in part)}/{len(part)}" if part else '-'  # noqa: E731
    wall = [d['wall_min_m'] for d in lane + box + push + hold + wait + kick]
    gap = [d['box']['gap_min_m'] for d in box + push + hold + wait if d.get('box') and d['box']['gap_min_m'] is not None]
    cpu = [(('주행 ', s['cpu_pct_driving']['nav']) if kind.startswith('L') else ('대기 ' if kind == 'R' else '대기(실물 시계) ', s['cpu_pct']['nav']))
           for kind in ('R', 'W', 'L-forward') for s, _, _ in runs[name, folder, kind] if s['cpu_pct'].get('nav')]
    text = ', '.join(f'{label}{np.mean([v for k, v in cpu if k == label]):.0f}%' for label in dict.fromkeys(k for k, _ in cpu))
    count = sum(len(v) for (n, f, _), v in runs.items() if (n, f) == (name, folder))
    more = [f'{label} {done(part)}' for label, part in (('다시 보내기', push), ('2초 뒤 보내기', wait), ('혼자 두기', hold)) if part]
    return [done(lane) + (f' (틀어 놓기 {done(kick)})' if kick else ''), done(box) + (f" ({', '.join(more)})" if more else ''), f'{100 * min(wall):.1f}' if wall else '-',
            f"{100 * np.mean([d['off_path_p95_m'] for d in lane if d['off_path_p95_m']]):.1f}" if lane else '-',
            f'{100 * np.mean(gap):.1f}' if gap else '-', text or '-', str(count)]


HEAD = ('| 설정 | 값 | 정방향 완주 | 상자 완주 | 벽 최소 cm | 경로 이탈 cm | 상자 앞 cm | Pi Nav2 CPU | 실행 | 판정 |\n'
        '|---|---|---|---|---|---|---|---|---|---|')
G, T, X, W = 'results_G_S15_P100_N120', 'results_T3_S30', 'results_W10_box60', 'results'
GROUPS = [
    ('기준', [('N0', G, '실제 설정', '기준'), ('N0', T, '실제 설정', '기준, Pi 대기 CPU'), ('F1_070', G, 'N0 + 벽 기준 70', '2단계 기준'),
             ('F1_070', T, '같음, SLAM 2', '주행 중 SLAM이 밀려 완주 3/5. SLAM 문제라 비교에서 뺌'), ('F1_070', X, '같음, SLAM 3', '상자 뒤 60초만 기다림'),
             ('F1_070', W, '같음, SLAM 3', '3단계 기준')]),
    ('벽으로 보는 기준 `global_costmap.lethal_cost_threshold` (원래 100, 고정 지도에서는 효과 없음)', [
        ('F1', G, '65', SAME + '상자를 치운 뒤 다시 시도 6번(70은 1번)'), ('F1_070', G, '**70**', 'SLAM 지도용으로 채택했으나 **고정 지도에서는 뺌**(벽이 모두 100)'),
        ('F1_075', G, '75', NO + '저장된 지도 20개 중 2개에서 벽이 뚫림'), ('F1_085', G, '85', NO + '11개에서 벽이 뚫림, 벽 0.1cm')]),
    ('앞을 보는 거리 `FollowPath.lookahead_dist` (원래 0.26m)', [
        ('F3_020', G, '0.20m', NO + '벽에 더 붙음'), ('F3_030', G, '0.30m', SAME + '벽 최소가 5cm 아래'), ('F3_035', G, '0.35m', NO + '3회 중 1회 완주 못 함'),
        ('F3_040', G, '0.40m', SAME + '벽 거리 차이가 회차 편차 안, 경로 이탈은 큼'), ('CTRL_drive_down', G, '0.80m', '일부러 나쁘게 한 값. 측정 도구가 구별함')]),
    ('장애물 앞 정지 `StopZone`, `use_collision_detection` (원래 없음, 켬)', [
        ('CTRL_safety_down', G, '안전 기능 끔', '일부러 나쁘게 한 값. 상자에 닿음'), ('K0_blind', G, '충돌 예측 끔', NO + '상자에 2.3cm까지 붙음. 예측은 켜 둠'),
        ('K1_004_blind', G, '정지 구역 4cm, 예측 끔', '상자에 닿지 않는 가장 얕은 값이라 N1에 채택'), ('K1_007_blind', G, '7cm, 예측 끔', SAME + '4cm로 충분'),
        ('K1_010_blind', G, '10cm, 예측 끔', SAME + '4cm로 충분'), ('N1', G, '**4cm, 예측 켬**', OK + '예비 장치. 예측이 먼저 세움'),
        ('N1', T, '같음, SLAM 2', 'SLAM이 밀린 회차 포함'), ('N1', X, '같음, SLAM 3', '상자 뒤 60초만 기다림'), ('N1', W, '같음, SLAM 3', '주행은 기준과 같음')]),
    ('지역 지도 칸 크기 `local_costmap.resolution` (원래 5cm)', [
        ('CTRL_cpu_up', T, '2.5cm + 갱신 10Hz', '일부러 CPU를 늘린 값. 늘어난 양이 회차 편차 안'),
        ('N2', W, '**2.5cm**', OK + '벽 6~7cm 앞에서 갇히던 문제가 없어짐. 대신 상자에 약 3cm 더 가까이 섬'), ('N2', X, '같음', '상자 뒤 60초만 기다림'),
        ('N2_W2', W, '2.5cm, 지도 2m (원래 3m)', SAME + 'CPU가 줄지 않음')]),
    ('벽 여유 `global_costmap.footprint_padding` 0.1m, 모르는 칸 `allow_unknown` false (원래 1cm, true)', [
        ('N3', W, '둘 다', '여유 0.1m는 **채택**, `allow_unknown`은 고정 지도에서 필요 없어 뺌')]),
    ('가까운 곳 덮어쓰기 `near_layer` 0.6m (원래 없음)', [('N4', W, 'N3 + 0.6m', 'SLAM 지도에 남는 상자 자국용. **고정 지도에서는 뺌**')]),
    ('제어와 주기: `N5` 위에서 하나씩', [
        ('N5', W, '20Hz / 20Hz / 10ms / 2.0m', '원래 값'), ('N5_C', W, '제어 주기 `controller_frequency` 10Hz', SAME + '1.7%p만 줄어 기준 2%p에 못 미침'),
        ('N5_V', W, '속도 평활 주기 `smoothing_frequency` 10Hz', SAME + '1.98%p만 줄고 장애물 반응이 늦어질 수 있음'),
        ('N5_B', W, '**행동 트리 주기 `bt_loop_duration` 50ms**', OK + '8.3%p 줄고 주행은 같음'),
        ('N5_P', W, '따라갈 경로 길이 `prune_distance` 1.0m', NO + '줄지 않고 1.0%p 늘어남'), ('N5_X', W, '넷 모두', '합친 효과 확인용')]),
    ('서버 구성 (원래 서버 11개, 각각 다른 프로세스)', [
        ('D_needed_servers', T, '필요한 5개만', '효과 확인용'), ('D_idle_servers', W, '안 쓰는 6개만', '아무 일도 안 하는 서버의 비용'),
        ('S1', W, '5개', '묶기와 합쳐 채택'), ('S2', W, '11개를 한 프로세스로', '빼기와 합쳐 채택'), ('S3', W, 'S2 + 프로세스 안 통신', SAME + '더하는 이득이 작음'),
        ('S12', W, '**5개를 한 프로세스로**', OK + '대기 CPU와 메모리가 가장 크게 줄어듦'), ('S123', W, 'S12 + 프로세스 안 통신', SAME + 'S12와 차이가 회차 편차 안')]),
    ('비용지도 층 빼기: 무엇이 CPU를 쓰는지', [
        ('D_carto', T, 'Nav2 없이 SLAM만', '기준'), ('D_no_voxel', T, '지역 장애물 층 없음', SAME + '줄지 않음'), ('D_no_local_inflation', T, '지역 팽창 층 없음', SAME + '줄지 않음'),
        ('D_no_global_obstacle', T, '전역 장애물 층 없음', SAME + '줄지 않음'), ('D_no_global_inflation', T, '전역 팽창 층 없음', SAME + '줄지 않음')]),
    ('고정 지도와 AMCL (실제 주행 조건)', [
        ('A0', W, '실제 설정 그대로', '**원래 설정**'), ('A1', W, '위에서 채택한 값을 모두 합침', NO + '다시 보내기 2회 모두 도중에 갇힘. 도착 오차도 큼'),
        ('A2', W, '**A1 + `amcl.update_min_d`, `update_min_a` 0.1**', SAME + 'CPU는 가장 낮지만 달리는 중 90초 멈춤이 한 번 나옴. 다시 보내기 4회 중 2회는 기준을 못 지킴'),
        ('A3', W, '**A2 + 서버 5개를 따로 띄움**', OK + '`A8`의 바탕. 방향을 12도 틀어 놓으면 멈춤'),
        ('A3_F2', W, 'A3 + 전역 지도 갱신 2Hz', SAME + '합격했지만 5Hz가 0.26초 더 빨리 길을 엶'), ('A3_F5', W, 'A3 + 전역 지도 갱신 5Hz', '단독으로는 합격, 합친 `A4`가 탈락해 쓰지 않음. 치운 상자가 가장 길게 0.40초 남음(1Hz는 1.34초)'),
        ('A3_T35', W, 'A3 + 도착 허용 오차 3.5cm', '단독으로는 합격, 합친 `A4`가 탈락해 쓰지 않음. 평균 도착 오차 7.4 → 6.0cm. 벽 최소의 평균은 1.9cm 줄어 한계(2cm)에 가까움'),
        ('A3_T25', W, 'A3 + 도착 허용 오차 2.5cm', SAME + '합격했지만 3.5cm보다 0.2cm만 좋음'), ('A4', W, 'A3 + 5Hz + 3.5cm', NO + '정방향 4회 중 1회가 11/14에서 경로를 못 찾고 멈춤. AMCL 방향이 11도 어긋난 순간이었음'),
        ('A5', W, 'A3 + 벽 여유 5cm (10cm 대신)', NO + '상자를 막 치웠을 때 다시 보내면 2회 모두 도착 못 함, 벽 4.1cm. 정방향 5회는 모두 완주'),
        ('A3_M', W, '**A3 + AMCL 레이저 모델 `likelihood_field_prob`**', OK + '방향 오차를 절반 아래로 줄임. 12도 틀어 놓아도 3/3 완주(`A3`는 0/3)'),
        ('A3_R', W, 'A3 + 막히면 지도를 지우고 새 길로 재시도', NO + '혼자 두기 4회 중 1회 도착 못 함. 상자 옆에서 몸을 돌리다 상자 4cm, 벽 3.4cm까지 붙음'),
        ('A3_RP', W, 'A3_R + 1초마다 길을 다시 찾음', NO + '혼자 두기는 모두 도착하지만 상자 6cm까지 붙는 회차가 있음(평균 10cm 규칙 위반)'),
        ('A3_C15', W, 'A3 + 충돌 예측 1.5초 (1.0초 대신)', OK + '상자 앞 13cm → 20cm. 정방향 3회 모두 완주'), ('A3_C20', W, 'A3 + 충돌 예측 2.0초', SAME + '합격했지만 1.5초로 충분함. 더 멀리 보면 좁은 곳에서 괜히 설 수 있음'),
        ('A3_L20', W, 'A3 + 앞을 보는 거리 0.20m (0.26m 대신)', SAME + '벽과 도착 오차가 그대로인데 한 바퀴가 11초 길어짐'), ('A3_L30', W, '0.30m', SAME + '좋아진 값이 1cm 미만'), ('A3_L35', W, '0.35m', SAME + '좋아진 값이 1cm 미만'), ('A3_L40', W, '0.40m', NO + '모서리를 잘라 달려 경로 이탈이 7cm에서 11cm로 늘어남'),
        ('A6', W, 'A3_M + 막히면 2초 쉬고 같은 길로 10번 재시도, 그다음 새 길', NO + '상자가 25초 넘게 남으면 새 길로 가려고 몸을 돌리다 상자 4cm까지 붙고, 1회는 갇힘'),
        ('A7', W, 'A6에서 새 길 찾기를 빼고 재시도 25번(약 65초)', SAME + '`A8`로 넘어가는 중간 단계. 1회만 달림'),
        ('A8', W, '**A7 + 충돌 예측 1.5초**', '**최종 추천**. 정방향 129회 중 129회 완주, 상자 시험 20회 모두 도착, 12도 틀어도 9/9 완주')]),
]
SKIPPED = [
    ('지역 지도 갱신 `local_costmap.update_frequency`', '2, 3, 4Hz'), ('지역 지도 발행 `publish_frequency`', '0.5, 1Hz'),
    ('지역 팽창 반경 `inflation_radius`', '0.3, 0.4, 0.5, 0.6m'), ('지역 레이저 범위', '2.0, 2.5m'), ('전역 지도 갱신 `global_costmap.update_frequency`', '0.25, 0.5, 0.75Hz'),
    ('전역 팽창 반경', '0.3, 0.4, 0.5, 0.6m'), ('SLAM 지도 발행 간격', '2, 3초'), ('제어 주기, 속도 평활 주기', '15Hz'), ('행동 트리 주기', '30ms'), ('따라갈 경로 길이', '1.5m'),
    ('정지 구역 7cm, 10cm + 예측 켬', '4cm로 충분해 만들지 않음')]

MAPS = {  # file: {setting: what is different, in plain words}
    'amcl': {'A0': '원래 실제 설정', 'A1': '채택한 값을 모두 합침', 'A2': 'A1 + AMCL 간격 10cm, 6도', 'A3': 'A2 + 서버를 따로 띄움'},
    'core': {'A3_F2': 'A3 + 전역 지도 갱신 2Hz', 'A3_F5': 'A3 + 전역 지도 갱신 5Hz', 'A3_T35': 'A3 + 도착 허용 오차 3.5cm', 'A3_T25': 'A3 + 도착 허용 오차 2.5cm', 'A4': 'A3 + 5Hz + 3.5cm'},
    'final': {'A8': 'A7 + 충돌 예측 1.5초', 'A7': '모델 + 같은 길로만 재시도', 'A6': '모델 + 재시도 뒤 새 길', 'A3_M': 'A3 + AMCL 모델만', 'A3_R': 'A3 + 지도를 지우고 재시도', 'A3_RP': 'A3_R + 1초마다 새 길', 'A5': 'A3 + 벽 여유 5cm'},
    'values': {'A3_C15': 'A3 + 충돌 예측 1.5초', 'A3_C20': 'A3 + 충돌 예측 2.0초', 'A3_L20': 'A3 + 앞을 보는 거리 0.20m', 'A3_L30': '0.30m', 'A3_L35': '0.35m', 'A3_L40': '0.40m'},
    'lethal': {'F1': '벽 기준 65', 'F1_070': '벽 기준 70', 'F1_075': '벽 기준 75', 'F1_085': '벽 기준 85', 'N0': '벽 기준 100 (원래 설정)'},
    'lookahead': {'F3_020': '앞을 보는 거리 0.20m', 'F3_030': '0.30m', 'F3_035': '0.35m', 'F3_040': '0.40m', 'CTRL_drive_down': '0.80m (일부러 나쁘게)'},
    'stop': {'K0_blind': '정지 구역 없음, 충돌 예측 끔', 'K1_004_blind': '정지 구역 4cm, 예측 끔', 'K1_007_blind': '정지 구역 7cm, 예측 끔',
             'K1_010_blind': '정지 구역 10cm, 예측 끔', 'CTRL_safety_down': '안전 기능 모두 끔 (일부러)'},
    'costmap': {'N1': '정지 구역 4cm, 예측 켬', 'N2': 'N1 + 지역 지도 칸 2.5cm', 'N3': 'N2 + 벽 여유 10cm, 모르는 칸 막기', 'N4': 'N3 + 가까운 곳 덮어쓰기 0.6m'},
    'rates': {'N5': '원래 주기', 'N5_C': '제어 주기 10Hz', 'N5_V': '속도 평활 주기 10Hz', 'N5_B': '행동 트리 주기 50ms', 'N5_P': '따라갈 경로 길이 1.0m', 'N5_X': '넷 모두'}}
ORIGINAL, ADOPTED = {'A0', 'N0', 'N5'}, {FINAL, 'N5_B', 'D_needed_servers', 'S1', 'N1', 'N2'}
CPU = {  # file: [(title, kind of run, value, {setting: label})]
    'cpu_driving': [('고정 지도와 AMCL로 달릴 때 (실제 주행 조건)', 'L-forward', 'machine', {
        'A0': '원래 실제 설정', 'A1': '채택한 값을 모두 합침', 'A2': 'A1 + AMCL 간격 10cm, 6도', 'A3': 'A2 + 서버를 따로 띄움',
        'A3_F2': 'A3 + 전역 지도 갱신 2Hz', 'A3_F5': 'A3 + 전역 지도 갱신 5Hz', 'A4': 'A3 + 5Hz + 도착 허용 오차 3.5cm', 'A8': 'A3 + AMCL 모델, 재시도, 예측 1.5초'}),
                    ('Cartographer로 달릴 때: 주기를 하나씩 바꿈', 'L-forward', 'machine', {
        'N5': '원래 주기', 'N5_C': '제어 주기 10Hz', 'N5_V': '속도 평활 주기 10Hz', 'N5_B': '행동 트리 주기 50ms', 'N5_P': '따라갈 경로 길이 1.0m', 'N5_X': '넷 모두'})],
    'cpu_idle': [('서버 구성 (주행 녹화 재생, 목표 없음, Cartographer 포함)', 'R', 'machine', {
        'N0': '원래: 11개, 따로', 'S2': '11개, 한 프로세스', 'S3': '11개, 한 프로세스 + 안쪽 통신', 'D_needed_servers': '필요한 5개만, 따로', 'S1': '5개, 따로 (다시 잼)',
        'S12': '5개, 한 프로세스', 'S123': '5개, 한 프로세스 + 안쪽 통신', 'D_idle_servers': '안 쓰는 6개만', 'D_carto': 'Nav2 없이 Cartographer만'}),
                 ('비용지도와 나머지 값 (주행 녹화 재생, 목표 없음): 바꿔도 거의 같음', 'R', 'machine', {
        'N0': '원래 설정', 'F1_070': '벽 기준 70', 'N1': '+ 정지 구역 4cm', 'N2': '+ 지역 지도 칸 2.5cm', 'N2_W2': '+ 지역 지도 크기 2m', 'CTRL_cpu_up': '칸 2.5cm + 갱신 10Hz (일부러)',
        'D_no_voxel': '지역 장애물 층 없음', 'D_no_local_inflation': '지역 팽창 층 없음', 'D_no_global_obstacle': '전역 장애물 층 없음', 'D_no_global_inflation': '전역 팽창 층 없음'})],
    'cpu_pc': [('PC에서만 잰 설정: Nav2 CPU, 1코어 기준', 'P', 'nav', {
        'F1': '벽 기준 65', 'F1_075': '벽 기준 75', 'F1_085': '벽 기준 85', 'F3_020': '앞을 보는 거리 0.20m', 'F3_030': '앞을 보는 거리 0.30m', 'F3_035': '앞을 보는 거리 0.35m',
        'F3_040': '앞을 보는 거리 0.40m', 'CTRL_drive_down': '앞을 보는 거리 0.80m', 'K0_blind': '예측 끔, 정지 구역 없음', 'K1_004_blind': '예측 끔, 정지 구역 4cm', 'K1_007_blind': '예측 끔, 정지 구역 7cm',
        'K1_010_blind': '예측 끔, 정지 구역 10cm', 'CTRL_safety_down': '안전 기능 모두 끔', 'A3_T35': '도착 허용 오차 3.5cm, 서버 5개', 'A3_T25': '도착 허용 오차 2.5cm, 서버 5개', 'N3': '벽 여유 10cm', 'N4': 'N3 + 가까운 곳 덮어쓰기',
        'A5': '벽 여유 5cm, 서버 5개', 'A3_M': 'AMCL 모델, 서버 5개', 'A6': 'AMCL 모델 + 재시도 뒤 새 길, 서버 5개', 'A7': 'AMCL 모델 + 같은 길로만 재시도, 서버 5개', 'A3_R': '지도를 지우고 재시도, 서버 5개', 'A3_RP': '1초마다 새 길, 서버 5개', 'A3_C15': '충돌 예측 1.5초, 서버 5개', 'A3_C20': '충돌 예측 2.0초, 서버 5개',
        'A3_L20': '앞을 보는 거리 0.20m, 서버 5개', 'A3_L30': '앞을 보는 거리 0.30m, 서버 5개', 'A3_L35': '앞을 보는 거리 0.35m, 서버 5개', 'A3_L40': '앞을 보는 거리 0.40m, 서버 5개'})]}
AMCL = {'base': '원래: 간격 25cm, 11도', 'u10': '간격 10cm, 6도 (채택)', 'u05': '간격 5cm, 3도', 'sig10': 'sigma_hit 0.1만', 'z9': 'z_hit 0.9만', 'u10_sig10': '10cm + sigma_hit 0.1',
        'u10_r35': '10cm + 레이저 3.5m', 'u10_z9': '10cm + z_hit 0.9', 'u05_z9': '5cm + z_hit 0.9', 'u10_z9_s10': '10cm + z_hit 0.9 + sigma_hit 0.1', 'u10_z9_b120': '10cm + z_hit 0.9 + 광선 120개'}
CANDIDATES = {'A0': '원래 실제 설정', 'A1': '채택한 값을 모두 합침', 'A2': 'A1 + AMCL 간격', 'A3': 'A2 + 서버 따로', 'A4': 'A3 + 5Hz + 3.5cm', 'A5': 'A3 + 벽 여유 5cm', 'A8': '모델, 재시도, 예측 1.5초', 'F1_070': '벽 기준 70', 'N3': '+ 정지 구역, 2.5cm, 벽 여유', 'N4': '+ 덮어쓰기 0.6m'}
BOX_AT = (2.04, 3.055)  # LOOP[1] + AHEAD of drive.py
SECOND_BOX_AT = (2.098, -0.007)  # places[8] of drive.py


def settings():
    lines, seen = [], set()
    for title, group in GROUPS:
        rows = [(n, f, v, verdict) for n, f, v, verdict in group if any(k[:2] == (n, f) for k in runs)]
        seen |= {(n, f) for n, f, _, _ in rows}
        lines += [f'### {title}', '', HEAD, *(f"| `{n}` | {v} | {' | '.join(cells(n, f))} | {verdict} |" for n, f, v, verdict in rows), '']
    left = {(n, f) for n, f, _ in runs} - seen
    assert not left, f'runs without a verdict: {left}'
    lines += ['### 돌리지 않은 값', '', '비용지도의 층을 통째로 빼도 CPU가 1%p 넘게 줄지 않아, 그 층의 값을 바꾸는 시험은 돌리지 않았습니다. 중간값은 끝값의 효과가 작거나 끝값을 바로 채택해 돌리지 않았습니다.', '',
              '| 파라미터 | 준비했던 값 |', '|---|---|', *(f'| {a} | {b} |' for a, b in SKIPPED)]
    (OUT / 'settings.md').write_text('\n'.join(lines) + '\n')


def statistics():
    names = [n for n in ('F1_070', 'N3', 'N4', 'A0', 'A1', 'A2', 'A3', 'A3_T35', 'A3_T25', 'A4', 'A5', 'A3_M', 'A3_C15', 'A3_C20', 'A3_L20', 'A3_L30', 'A3_L35', 'A3_L40', 'A8') if any(k[0] == n and k[1] == W for k in runs)]
    lines = []
    for title, kinds, value in (
            ('정방향: 벽까지 가장 가까운 거리 cm (클수록 좋음)', ('P-forward', 'L-forward'), lambda d: 100 * d['wall_min_m']),
            ('정방향: 도착 오차가 가장 큰 목표 cm (작을수록 좋음)', ('P-forward', 'L-forward'), lambda d: 100 * d['goal_error_max_m']),
            ('상자 앞 거리 cm', ('P-box', 'P-box-push'), lambda d: 100 * d['box']['gap_min_m'])):
        lines += [f'### {title}', '', '| 순위 | 설정 | 횟수 | 최소 | 중앙값 | 평균 | 편차 | 최대 |', '|---|---|---|---|---|---|---|---|']
        table = [(n, np.array([value(d) for d in drives(n, W, *kinds)])) for n in names]
        table = sorted([(n, v) for n, v in table if len(v) >= 3], key=lambda r: r[1].mean(), reverse='작을수록' not in title)
        lines += [f'| {i} | `{n}` | {len(v)} | {v.min():.1f} | {np.median(v):.1f} | {v.mean():.1f} | {v.std(ddof=1):.1f} | {v.max():.1f} |'
                  for i, (n, v) in enumerate(table, 1)] + ['']
    (OUT / 'statistics.md').write_text('\n'.join(lines))


def style(ax, title):
    ax.set_title(title, loc='left', fontsize=12, fontweight='bold')
    ax.spines[['top', 'right']].set_visible(False)


def figures(seed):
    font = '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc'
    font_manager.fontManager.addfont(font)
    plt.rcParams.update({'font.family': font_manager.FontProperties(fname=font).get_name(), 'text.color': '#1f1f1f'})
    fig, axes = plt.subplots(1, 2, figsize=(12, 5.6), dpi=110, layout='constrained')
    for ax, name, label in zip(axes, (BASE, FINAL), ('원래 설정', '최종 설정')):
        drive, path = next((d, n) for _, d, n in runs[name, W, 'P-forward'] if d['seed'] == seed)
        data = np.load(path + '.drive.npz')
        for x0, y0, x1, y1 in wall_boxes():
            ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, color='#3a3a3a'))
        ax.plot(data['track'][:, 1], data['track'][:, 2], color='#2a78d6', lw=1.6)
        near, end = drive['wall_min_at'], data['track'][-1]
        ax.plot(near[1], near[2], 'o', ms=13, mfc='none', mec='#d03b3b', mew=2.2)
        ax.annotate(f"벽까지 {100 * drive['wall_min_m']:.1f}cm", (near[1], near[2]), xytext=(-12, -24), textcoords='offset points',
                    ha='right', color='#d03b3b', fontweight='bold', bbox={'fc': 'white', 'ec': 'none', 'pad': 1, 'alpha': 0.85})
        ax.plot(end[1], end[2], 's', ms=8, color='#1f1f1f')
        ax.set_title(f"{label} ({name}, 시드 {seed}): 목표 {drive['goals_reached']}/{drive['goals']}곳 도착", loc='left', fontsize=13, fontweight='bold')
        ax.set_aspect('equal')
        ax.axis('off')
    fig.get_layout_engine().set(w_pad=0.15)
    fig.supxlabel('파란 선: 실제로 지나간 길, 빨간 원: 벽에 가장 가까웠던 곳, 검은 네모: 끝난 곳', fontsize=10)
    fig.savefig(OUT / 'drives.png')
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(12, 3.9), dpi=110, layout='constrained')
    colors, names = ('#8a8a86', '#2a78d6'), ('원래', '최종')
    load = {n: [s for kind in ('L-forward',) for s, _, _ in runs[n, W, kind]] for n in (BASE, FINAL)}
    for i, n in enumerate((BASE, FINAL)):
        values = [np.mean([s['cpu_pct_' + part]['machine'] for s in load[n] if 'cpu_pct_' + part in s]) for part in ('idle', 'driving')] if load[n] else [0, 0]
        bars = axes[0].bar(np.arange(2) + 0.38 * i - 0.19, values, 0.34, color=colors[i], label=names[i])
        axes[0].bar_label(bars, fmt='%.0f%%', fontsize=10)
    axes[0].set_xticks([0, 1], ['서 있을 때', '달릴 때'])
    axes[0].set_yticks([])
    axes[0].spines['left'].set_visible(False)
    axes[0].legend(frameon=False)
    style(axes[0], 'Pi 전체 CPU (낮을수록 좋음)')
    for ax, title, key, limit in ((axes[1], '도착 오차, 회차별 최대 cm (낮을수록 좋음)', 'goal_error_max_m', None), (axes[2], '벽 최소 거리 cm (높을수록 좋음)', 'wall_min_m', 5)):
        for i, n in enumerate((BASE, FINAL)):
            v = [100 * d[key] for d in drives(n, W, 'P-forward', 'L-forward') if d[key]]
            ax.plot(i + np.linspace(-0.12, 0.12, len(v)), v, 'o', ms=8, color=colors[i], alpha=0.85)
            ax.plot([i - 0.22, i + 0.22], [np.mean(v)] * 2, color='#1f1f1f', lw=1.6)
            ax.annotate(f'{np.mean(v):.1f}', (i + 0.24, np.mean(v)), va='center', fontweight='bold')
        if limit:
            ax.axhline(limit, color='#d03b3b', lw=1, ls='--')
            ax.annotate('한계 5cm', (1.45, limit), color='#d03b3b', ha='right', va='bottom', fontsize=9)
        ax.set_xticks([0, 1], names)
        ax.set_xlim(-0.5, 1.5)
        ax.set_ylim(0)
        style(ax, title)
    fig.get_layout_engine().set(w_pad=0.15)
    fig.savefig(OUT / 'cost_quality.png')
    plt.close(fig)


def maps():
    """One figure per group. Every setting has a map with all its forward drives and, below it, one with all its drives with the box."""
    driven = {name for (name, _, _), part in runs.items() if any(d for _, d, _ in part)}
    listed = [n for names in MAPS.values() for n in names]
    assert sorted(listed) == sorted(driven), f'not on the maps, or twice: {set(listed) ^ driven}'
    total = 0
    for file, names in MAPS.items():
        kinds = []
        for label, color, kind in (('정방향', '#2a78d6', 'forward'), ('방향 12도 틀기', '#4a3aa7', 'forward-kick'), ('반대 방향', '#1baf7a', 'reverse'), ('상자', '#eb6834', 'box'),
                                   ('상자 두 개를 차례로', '#eb6834', 'boxes-twice'), ('상자 하나는 끝까지', '#eb6834', 'boxes-stay')):
            part = {n: [(d, path, f == T) for (m, f, k), v in runs.items() if m == n and ('box' in k and 'boxes' not in k if kind == 'box' else k.endswith(kind)) for _, d, path in v if d] for n in names}
            if any(part.values()):
                kinds.append((label, color, part))
        dense = file in ('final', 'values')  # many of these were made for one kind of drive only, so leave no gaps
        wide = 4 if len(names) == 4 or dense else 3
        lines = [[(kind, n) for n in list(names)[i:i + wide]] for i in range(0, len(names), wide) for kind in kinds]
        if dense:
            made = [(kind, n) for kind in kinds for n in names if kind[2][n]]
            lines = [made[i:i + wide] for i in range(0, len(made), wide)]
        fig, axes = plt.subplots(len(lines), wide, figsize=(3.3 * wide, 3.45 * len(lines) + 0.8), dpi=110, layout='constrained', squeeze=False)
        for ax in axes.flat:
            ax.axis('off')
        for line, row in zip(axes, lines):
            for ax, ((label, color, part), name) in zip(line, row):
                if not part[name]:
                    ax.set_title(f'{name}\n{label} 시험은 하지 않음', fontsize=11, loc='left', color='#6b6b68')
                    continue
                for x0, y0, x1, y1 in wall_boxes():
                    ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, color='#3a3a3a'))
                for x, y in [BOX_AT, SECOND_BOX_AT][:0 if '상자' not in label else 1 if label == '상자' else 2]:
                    ax.add_patch(plt.Rectangle((x - 0.1, y - 0.1), 0.2, 0.2, color='#b9b9b4'))
                used = [d for d, _, slam in part[name] if not slam]
                left_out = len(part[name]) - len(used)  # Cartographer fell behind in this folder, so settings.md does not compare them either
                for d, path, slam in part[name]:
                    track = np.load(path + '.drive.npz')['track']
                    ax.plot(track[::10, 1], track[::10, 2], color='#8a8a86' if slam else color, lw=1.2, alpha=0.6, ls='--' if slam else '-')
                    if d['goals_reached'] < d['goals']:
                        ax.plot(*track[-1, 1:3], 'X', ms=9, mfc='#8a8a86' if slam else '#d03b3b', mec='white', mew=1, zorder=5)
                near = min(used, key=lambda d: d['wall_min_m'])
                ax.plot(*near['wall_min_at'][1:3], 'o', ms=12, mfc='none', mec='#d03b3b', mew=1.8, zorder=6)
                done = sum(d['goals_reached'] == d['goals'] for d in used)
                ax.set_title(name + (' (최종)' if name == FINAL else '') + f'\n{names[name]}', fontsize=11, fontweight='bold', loc='left')
                ax.text(0, -0.02, f"{label} 완주 {done}/{len(used)}, 벽 최소 {100 * near['wall_min_m']:.1f}cm" + (f' (회색 {left_out}회 제외)' if left_out else ''), fontsize=10.5, va='top', transform=ax.transAxes)
                ax.set_aspect('equal')
                total += len(part[name])
        fig.supxlabel('선: 지나간 길(회차를 겹침), 빨간 원: 벽에 가장 가까웠던 곳, 빨간 X: 끝까지 못 간 회차의 끝' + (', 회색 네모: 상자' if '상자' in kinds[-1][0] else '')
                       + ('\n회색 점선: Cartographer가 밀려 비교에서 뺀 회차' if {'N1', 'F1_070'} & set(names) else ''), fontsize=10)
        fig.get_layout_engine().set(h_pad=0.12)
        fig.savefig(OUT / f'tracks_{file}.png')
        plt.close(fig)
    print(f'maps: {len(listed)} settings, {total} drives')


def cpu():
    """One bar per setting, with a dot for every run. Pi and PC values are in separate figures because they cannot be compared."""
    measured = {name for (name, _, _), part in runs.items() if part}
    listed = {n for parts in CPU.values() for _, _, _, names in parts for n in names}
    assert listed == measured, f'without a CPU bar, or without a run: {listed ^ measured}'
    for file, parts in CPU.items():
        fig, axes = plt.subplots(len(parts), 1, figsize=(9.5, 0.4 * sum(len(p[3]) + 2.4 for p in parts)), dpi=110, layout='constrained', squeeze=False,
                                 sharex=True, height_ratios=[len(p[3]) + 0.6 for p in parts])
        for ax, (title, kind, key, names) in zip(axes[:, 0], parts):
            for y, (name, label) in enumerate(names.items()):
                values = [(s['cpu_pct_driving'] if kind == 'L-forward' else s['cpu_pct'])[key] for (n, _, k), v in runs.items() if n == name and k.startswith(kind) for s, _, _ in v]
                mean = np.mean(values)
                color = '#8a8a86' if name in ORIGINAL else '#2a78d6' if name in ADOPTED and file != 'cpu_pc' else '#a9c9ef'
                ax.barh(y, mean, 0.68, color=color)
                ax.plot(values, [y] * len(values), 'o', ms=3.5, color='#1f1f1f', alpha=0.55)
                ax.annotate(f'{mean:.0f}%', (max(values), y), xytext=(7, 0), textcoords='offset points', va='center', fontsize=11, fontweight='bold')
            ax.set_yticks(range(len(names)), [f'{label}  ({name})' + (' 최종' if name == FINAL else '') for name, label in names.items()], fontsize=10.5)
            ax.invert_yaxis()
            ax.set_xticks([])
            ax.spines['bottom'].set_visible(False)
            ax.tick_params(axis='y', length=0)
            style(ax, title)
        axes[0, 0].set_xlim(0)
        fig.supxlabel('막대: 평균, 점: 회차 하나. 낮을수록 좋음.  ' + ('PC 값이라 Pi 값과 비교할 수 없음' if file == 'cpu_pc' else 'Pi 전체 CPU, 4코어를 모두 쓰면 100%\n회색: 원래, 진한 파랑: 채택, 연한 파랑: 시험만 함'), fontsize=10)
        fig.savefig(OUT / f'{file}.png')
        plt.close(fig)
    print(f'cpu: {len(listed)} settings')


def amcl_values():
    """Largest position error of every AMCL value, one panel per recorded drive, because values can only be compared on the same drive."""
    fig, axes = plt.subplots(1, 2, figsize=(11.5, 5.2), dpi=110, layout='constrained', sharex=True, sharey=True)
    seen = set()
    for ax, file, title in zip(axes, ('amcl_replay_s22.txt', 'amcl_replay_s27.txt'), ('녹화 1', '녹화 2')):
        found = {m[1]: (float(m[2]), float(m[3])) for m in re.finditer(r'^(\w+) +\d+ \| ([\d.]+) [\d.]+ ([\d.]+) \|', (OUT / file).read_text(), re.M)}
        seen |= set(found)
        for y, name in enumerate(AMCL):
            if name not in found:
                ax.annotate('재지 않음', (0, y), xytext=(6, 0), textcoords='offset points', va='center', fontsize=9.5, color='#6b6b67')
                continue
            mean, worst = found[name]
            ax.barh(y, worst, 0.68, color={'base': '#8a8a86', 'u10': '#2a78d6'}.get(name, '#a9c9ef'))
            ax.plot([mean, mean], [y - 0.34, y + 0.34], color='#1f1f1f', lw=2)
            ax.annotate(f'{worst:.1f}', (worst, y), xytext=(5, 0), textcoords='offset points', va='center', fontsize=11, fontweight='bold')
        ax.set_yticks(range(len(AMCL)), AMCL.values(), fontsize=10.5)
        ax.set_xticks([])
        ax.spines['bottom'].set_visible(False)
        ax.tick_params(axis='y', length=0)
        style(ax, f'{title}: AMCL 위치 오차 cm')
    assert seen == set(AMCL), f'not in the figure, or not measured: {seen ^ set(AMCL)}'
    axes[0].invert_yaxis()
    fig.supxlabel('막대: 가장 컸던 오차, 검은 세로줄: 평균 오차. 짧을수록 좋음.  회색: 원래, 진한 파랑: 채택, 연한 파랑: 시험만 함', fontsize=10)
    fig.savefig(OUT / 'amcl_values.png')
    plt.close(fig)


def candidates():
    """Every run of the main candidates as a dot, so the spread and the number of runs can be seen."""
    fig, axes = plt.subplots(1, 3, figsize=(13, 5.4), dpi=110, layout='constrained', sharey=True)
    lane, box = ('P-forward', 'L-forward'), ('P-box', 'P-box-push')
    rows = {n: i + 0.8 * (not n.startswith('A')) for i, n in enumerate(CANDIDATES)}  # a gap between the two conditions
    for ax, title, kinds, value, limit in (
            (axes[0], '벽 최소 거리 cm (오른쪽이 좋음)', lane, lambda d: d['wall_min_m'], 5), (axes[1], '회차별 최대 도착 오차 cm (왼쪽이 좋음)', lane, lambda d: d['goal_error_max_m'], None),
            (axes[2], '상자 앞 거리 cm (오른쪽이 좋음)', box, lambda d: d['box']['gap_min_m'], None)):
        for name, y in rows.items():
            v = [100 * value(d) for d in drives(name, W, *kinds)]
            color = '#8a8a86' if name == 'A0' else '#2a78d6' if name == FINAL else '#7fb0ea'
            ax.plot(v, [y] * len(v), 'o', ms=8, color=color, alpha=0.7, mec='white', mew=0.8)
            ax.plot([np.mean(v)] * 2, [y - 0.3, y + 0.3], color='#1f1f1f', lw=2)
            ax.annotate(f'{np.mean(v):.1f}', (np.mean(v), y - 0.3), xytext=(0, 1), textcoords='offset points', ha='center', va='bottom', fontsize=10, fontweight='bold')
        if limit:
            ax.axvline(limit, color='#d03b3b', lw=1, ls='--')
            ax.annotate(f'한계 {limit}cm', (limit, max(rows.values()) + 0.5), color='#d03b3b', ha='right', va='center', fontsize=9, xytext=(-4, 0), textcoords='offset points')
        ax.axhline(sum(n.startswith('A') for n in rows) - 0.1, color='#d5d5d0', lw=1)
        ax.set_xlim(0)
        ax.set_ylim(max(rows.values()) + 0.7, -0.8)
        ax.set_yticks(list(rows.values()), [f'{CANDIDATES[n]}  ({n})' + (' 최종' if n == FINAL else '') for n in rows], fontsize=10.5)
        ax.tick_params(axis='y', length=0)
        style(ax, title)
    fig.supxlabel('점: 회차 하나, 검은 세로줄과 숫자: 평균.  회색: 원래, 진한 파랑: 최종.  가로줄 위: 고정 지도와 AMCL, 아래: Cartographer (서로 비교하지 않음)', fontsize=10)
    fig.savefig(OUT / 'candidates.png')
    plt.close(fig)


def core():
    """Every single measurement of the two values that were tested last, next to the setting they started from."""
    fig, axes = plt.subplots(1, 3, figsize=(13, 4.4), dpi=110, layout='constrained')
    rate = {'A3': '1Hz (지금)', 'A3_F2': '2Hz', 'A3_F5': '5Hz'}
    near = {'A3': '4.5cm (지금)', 'A3_T35': '3.5cm', 'A3_T25': '2.5cm', 'A4': '5Hz + 3.5cm (A4, 탈락)'}
    for ax, title, names, values, limit in (
            (axes[0], '치운 상자가 경로를 막은 시간 초 (왼쪽이 좋음)', rate, lambda n: [b - a for d in drives(n, W, 'P-box-blink') for _, a, b in d['box']['blinks']], None),
            (axes[1], '도착 오차 cm, 목표마다 (왼쪽이 좋음)', near, lambda n: [100 * r['error_m'] for d in drives(n, W, 'P-forward') for r in d['records'] if r['status'] == 'ok'], None),
            (axes[2], '벽 최소 거리 cm, 회차마다 (오른쪽이 좋음)', near, lambda n: [100 * d['wall_min_m'] for d in drives(n, W, 'P-forward')], 5)):
        for y, name in enumerate(names):
            v = values(name)
            color = '#8a8a86' if name == 'A3' else '#7fb0ea'
            ax.plot(v, y + (np.linspace(-0.16, 0.16, len(v)) if len(v) > 5 else np.zeros(len(v))), 'o', ms=7, color=color, alpha=0.6, mec='white', mew=0.6)
            ax.plot([np.mean(v)] * 2, [y - 0.3, y + 0.3], color='#1f1f1f', lw=2)
            ax.annotate(f'{np.mean(v):.2f}' if ax is axes[0] else f'{np.mean(v):.1f}', (np.mean(v), y - 0.3), xytext=(0, 1), textcoords='offset points', ha='center', va='bottom', fontsize=10.5, fontweight='bold')
        if limit:
            ax.axvline(limit, color='#d03b3b', lw=1, ls='--')
            ax.annotate(f'한계 {limit}cm', (limit, len(names) - 0.55), color='#d03b3b', ha='right', va='center', fontsize=9, xytext=(-4, 0), textcoords='offset points')
        ax.set_xlim(0)
        ax.set_ylim(len(names) - 0.4, -0.7)
        ax.set_yticks(range(len(names)), names.values(), fontsize=10.5)
        ax.tick_params(axis='y', length=0)
        style(ax, title)
    fig.supxlabel('점: 한 번 잰 값, 검은 세로줄과 숫자: 평균.  회색: 바탕이 된 설정(A3), 파랑: A3에서 값을 바꾼 것', fontsize=10)
    fig.savefig(OUT / 'core.png')
    plt.close(fig)


def startup():
    """How often Nav2 did not start, per condition of startup/run.sh, with the highest rate that the count still allows (95 %)."""
    table = [{**json.loads(line), 'range': host or json.loads(line)['range']} for file, host in (('startup.jsonl', ''), ('pi.jsonl', 'Pi')) for line in open(OUT.parent / 'startup' / file)]
    names = {('LOCALHOST', 'A0', '0'): '서버 11개, 시험용 통신', ('LOCALHOST', 'A3', '0'): '서버 5개(A3), 시험용 통신', ('LOCALHOST', 'A0', '5'): '서버 11개, 시험용 통신,\n관리 노드 5초 늦게',
             ('SUBNET', 'A0', '0'): '서버 11개, 실물과 같은 통신', ('SUBNET', 'A3', '0'): '서버 5개(A3), 실물과 같은 통신',
             ('Pi', 'A0', '0'): 'Pi: 서버 11개', ('Pi', 'A3', '0'): 'Pi: 서버 5개(A3)', ('Pi', 'A3', '5'): 'Pi: 서버 5개(A3),\n관리 노드 5초 늦게'}
    fig, ax = plt.subplots(figsize=(10, 5.6), dpi=110, layout='constrained')
    for y, (key, name) in enumerate(names.items()):
        part = [r for r in table if (r['range'], r['id'], str(r['delay'])) == key]
        hung = sum(not r['result'].startswith('ok') for r in part)
        limit = 100 * beta.ppf(0.95, hung + 1, len(part) - hung)
        ax.barh(y, 100 * hung / len(part), 0.5, color='#2a78d6' if key[1] == 'A3' else '#8a8a86')
        ax.plot([100 * hung / len(part), limit], [y, y], color='#1f1f1f', lw=1.2)
        ax.plot([limit] * 2, [y - 0.12, y + 0.12], color='#1f1f1f', lw=1.2)
        ax.annotate(f'{len(part)}번 중 {hung}번', (limit, y), xytext=(7, 0), textcoords='offset points', va='center', fontsize=11, fontweight='bold')
    ax.set_yticks(range(len(names)), names.values(), fontsize=10.5)
    ax.tick_params(axis='y', length=0)
    ax.invert_yaxis()
    ax.set_xlim(0, ax.get_xlim()[1] * 1.15)
    style(ax, '켜지지 못한 비율 % (왼쪽이 좋음)')
    fig.supxlabel('막대: 잰 비율, 가는 선의 끝: 이 횟수로 아직 배제할 수 없는 비율(95%).  회색: 서버 11개, 파랑: 서버 5개', fontsize=9.5)
    fig.savefig(OUT / 'startup.png')
    plt.close(fig)


def margin():
    """The wall margin of 5 cm (A5) next to 10 cm (A3): every drive."""
    names = {'A3': '10cm (A3)', 'A5': '5cm (A5)'}
    fig, axes = plt.subplots(1, 3, figsize=(13, 2.9), dpi=110, layout='constrained')
    for ax, title, values, limit in (
            (axes[0], '정방향: 벽 최소 거리 cm (오른쪽이 좋음)', lambda n: [100 * d['wall_min_m'] for d in drives(n, W, 'P-forward')], 5),
            (axes[1], '상자를 막 치웠을 때: 벽 최소 거리 cm', lambda n: [100 * d['wall_min_m'] for d in drives(n, W, 'P-box-push')], 5),
            (axes[2], '정방향: 도착 오차 cm, 회차별 최대 (왼쪽이 좋음)', lambda n: [100 * d['goal_error_max_m'] for d in drives(n, W, 'P-forward')], None)):
        for y, name in enumerate(names):
            v = values(name)
            ax.plot(v, [y] * len(v), 'o', ms=8, color='#8a8a86' if name == 'A3' else '#7fb0ea', alpha=0.8, mec='white', mew=0.8)
            ax.plot([np.mean(v)] * 2, [y - 0.25, y + 0.25], color='#1f1f1f', lw=2)
            ax.annotate(f'{np.mean(v):.1f}', (np.mean(v), y - 0.25), xytext=(0, 1), textcoords='offset points', ha='center', va='bottom', fontsize=10.5, fontweight='bold')
        if limit:
            ax.axvline(limit, color='#d03b3b', lw=1, ls='--')
            ax.annotate(f'한계 {limit}cm', (limit, 1.5), color='#d03b3b', ha='right', va='center', fontsize=9, xytext=(-4, 0), textcoords='offset points')
        ax.set_xlim(0)
        ax.set_ylim(1.65, -0.7)
        ax.set_yticks([0, 1], names.values(), fontsize=10.5)
        ax.tick_params(axis='y', length=0)
        style(ax, title)
    fig.supxlabel('점: 주행 한 번, 검은 세로줄과 숫자: 평균', fontsize=9.5)
    fig.savefig(OUT / 'margin.png')
    plt.close(fig)


def amcl_heading():
    """Heading error at the start of a leg for every AMCL setting of amcl/stage1.json, the same eight drives for each."""
    names = {'base': '지금까지의 값', 'prob': '레이저 모델 likelihood_field_prob', 'r80': '회전 오차 alpha1 0.8', 'a80': 'alpha1~4 모두 0.8', 'r40': 'alpha1 0.4', 'a40': 'alpha1~4 모두 0.4', 'a10': 'alpha1~4 모두 0.1',
             'sig05': 'sigma_hit 0.05', 'sig10': 'sigma_hit 0.1', 'z70': 'z_hit 0.7', 'z90': 'z_hit 0.9', 'z95': 'z_hit 0.95', 't05': 'alpha2 0.05', 't40': 'alpha2 0.4',
             'p4k': '입자 최대 4000개', 'p8k': '입자 최대 8000개', 'b120': '광선 120개', 'b180': '광선 180개', 'b360': '광선 360개', 'ua05': '간격 3도마다', 'ud05': '간격 5cm마다', 'ri2': '두 번에 한 번만 다시 뽑기',
             'ref3': '출발 전 제자리 갱신 3번', 'ref10': '출발 전 제자리 갱신 10번'}
    rows = [json.loads(line) for line in open(ROOT / 'amcl/stage1.jsonl')]
    assert {r['setting'] for r in rows} == {*names, 'base2'}
    legs = {n: np.abs(np.concatenate([r['leg_heading_deg'][1:] for r in rows if r['setting'] in (n, 'base2' if n == 'base' else n)])) for n in names}
    order = sorted(names, key=lambda n: legs[n].mean())
    fig, ax = plt.subplots(figsize=(10, 8.2), dpi=110, layout='constrained')
    for y, n in enumerate(order):
        ax.barh(y, legs[n].mean(), 0.66, color={'base': '#8a8a86', 'prob': '#2a78d6'}.get(n, '#a9c9ef'))
        ax.plot([legs[n].mean(), np.percentile(legs[n], 95)], [y, y], color='#1f1f1f', lw=1)
        ax.annotate(f'{legs[n].mean():.1f}', (np.percentile(legs[n], 95), y), xytext=(6, 0), textcoords='offset points', va='center', fontsize=10.5, fontweight='bold')
    ax.set_yticks(range(len(order)), [names[n] for n in order], fontsize=10.5)
    ax.tick_params(axis='y', length=0)
    ax.invert_yaxis()
    ax.set_xlim(0)
    style(ax, '다음 구간으로 떠날 때 AMCL의 방향 오차, 도 (왼쪽이 좋음)')
    fig.supxlabel('막대와 숫자: 평균, 가는 선의 끝: 100번 중 95번은 이보다 작음.  같은 주행 녹화 8개, 값마다 104구간.  회색: 원래, 진한 파랑: 채택', fontsize=9.5)
    fig.savefig(OUT / 'amcl_heading.png')
    plt.close(fig)


def recovery():
    """What each setting does when something goes wrong; one dot is one drive, a red cross is a drive that did not arrive."""
    names = {'A3': '재시도 없음 (A3)', 'A3_M': 'AMCL 모델만 (A3_M)', 'A3_R': '지도를 지우고 재시도 (A3_R)', 'A3_RP': '+ 1초마다 새 길 (A3_RP)', 'A6': '모델 + 재시도, 그다음 새 길 (A6)', 'A7': '모델 + 같은 길로만 재시도 (A7)', 'A8': 'A7 + 충돌 예측 1.5초 (A8)'}
    fig, axes = plt.subplots(1, 4, figsize=(16, 4.9), dpi=110, layout='constrained', sharey=True)
    for ax, title, kind, value, limit in (
            (axes[0], '방향을 12도 틀 때: 도착한 곳 (14곳)', 'P-forward-kick', lambda d: d['goals_reached'], None),
            (axes[1], '상자를 치우고 그냥 둘 때: 상자까지 cm', 'P-box-hold', lambda d: 100 * d['box']['gap_min_m'], None),
            (axes[2], '치운 순간 다시 보낼 때: 상자까지 cm', 'P-box-push', lambda d: 100 * d['box']['gap_min_m'], None),
            (axes[3], '치운 순간 다시 보낼 때: 벽 최소 cm', 'P-box-push', lambda d: 100 * d['wall_min_m'], 5)):
        for y, name in enumerate(names):
            part = drives(name, W, kind)
            if not part:
                ax.annotate('시험 안 함', (0, y), xytext=(6, 0), textcoords='offset points', va='center', fontsize=9.5, color='#6b6b67')
                continue
            spread = np.linspace(-0.2, 0.2, len(part)) if len(part) > 1 else [0]
            for d, dy in zip(part, spread):
                fine = d['box']['alone'] == 'ok' if kind == 'P-box-hold' else d['goals_reached'] == d['goals']
                ax.plot(value(d), y + dy, 'o' if fine else 'X', ms=8 if fine else 10, color='#d03b3b' if not fine else '#2a78d6' if name == FINAL else '#7fb0ea', mec='white', mew=0.8)
            fine = sum(d['box']['alone'] == 'ok' if kind == 'P-box-hold' else d['goals_reached'] == d['goals'] for d in part)
            ax.annotate(f'{fine}/{len(part)}', (1, y), xycoords=('axes fraction', 'data'), xytext=(-4, 0), textcoords='offset points', ha='right', va='center', fontsize=11.5, fontweight='bold')
        if limit:
            ax.axvline(limit, color='#d03b3b', lw=1, ls='--')
        ax.set_xlim(0, 30 if '상자까지' in title else 19)
        ax.set_ylim(len(names) - 0.5, -0.6)
        ax.set_yticks(range(len(names)), names.values(), fontsize=10.5)
        ax.tick_params(axis='y', length=0)
        style(ax, title)
    fig.supxlabel('점: 주행 한 번, 빨간 X: 스스로 도착하지 못함, 오른쪽 숫자: 도착한 회차.  빨간 점선: 벽 한계 5cm', fontsize=9.5)
    fig.savefig(OUT / 'recovery.png')
    plt.close(fig)


if __name__ == '__main__':
    settings()
    statistics()
    both = {d['seed'] for d in drives(BASE, W, 'P-forward')} & {d['seed'] for d in drives(FINAL, W, 'P-forward')}
    figures(min(both))
    maps()
    cpu()
    amcl_values()
    candidates()
    core()
    startup()
    margin()
    amcl_heading()
    recovery()
    print('written: settings.md, statistics.md, drives.png, cost_quality.png; seed', min(both))
