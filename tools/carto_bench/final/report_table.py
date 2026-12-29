"""Record and verdict of every setting ever tried, as Markdown. Run in carto_bench: python3 final/report_table.py > final/settings.md
Errors: mean over the drives a setting shares with its base (PC replay, drift-corrected trajectory). CPU: Pi seconds on the 4-minute drive; PC ratio is only a rough guide."""
import collections, glob, json, re, statistics as st

SPEC = json.load(open('experiments.json'))
err, cpu, pi, runs = (collections.defaultdict(lambda: collections.defaultdict(list)) for _ in range(4))
for f in glob.glob('results/*.json'):
    try:
        j = json.load(open(f)); c, b, s = j['config'], j['bag'], j['cpu_s']['slam']
    except (KeyError, ValueError, TypeError):
        continue
    runs[c][b].append(1)
    if j.get('duration'):
        continue
    if j['host'] == 'docker':
        cpu[c][b].append(s); a = (j.get('accuracy') or {}).get('ate_rmse_m'); a and err[c][b].append(a * 1e3)
    elif j['host'] == 'pa28pi' and b == 'arena_tune':
        pi[c][b].append(s)

FIRST = lambda b: b.startswith(('arena_lap', 'live_E0'))
THREE = lambda b: b.startswith(('arena_tune', 'arena_check')) and 'long' not in b
def pair(c, base, kind):
    B = [b for b in err[c] if kind(b) and err[base].get(b)]
    return f"{st.mean(st.mean(err[base][b]) for b in B):.1f} → **{st.mean(st.mean(err[c][b]) for b in B):.1f}** ({len(B)})" if B else '-'
def ratio(c, base):
    B = [b for b in cpu[c] if cpu[base].get(b) and 'long' not in b]
    return f"{st.mean(st.mean(cpu[c][b]) / st.mean(cpu[base][b]) for b in B):.2f}" if B else '-'
def row(c, base, value, verdict):
    seen.add(c); p = pi[c]['arena_tune']; base = 'E0' if re.fullmatch(r'E\d+[a-z]?', c) else base  # tried on top of the original setting
    return f"| `{c}` | {value} | {pair(c, base, FIRST)} | {pair(c, base, THREE)} | {ratio(c, base)} | {f'{st.mean(p):.0f}초' if p else '-'} | {sum(map(len, runs[c].values()))} | {verdict} |"
seen = set()
HEAD = '| 설정 | 값 | 첫 바퀴 오차 mm (주행 수) | 3바퀴 오차 mm (주행 수) | PC CPU 비율 | Pi CPU | 실행 | 판정 |\n|---|---|---|---|---|---|---|---|'
OK, NO, SAME = '**채택**. ', '탈락. ', '미채택. '
GROUPS = [
 ('기준과 대조', 'E0', [
  ('E0', '원래 설정', '기준. 첫 바퀴에서 벽이 두 겹'), ('B1', '원래 설정 + `odometry_rotation_weight` 1e4', '1단계 뒤의 새 기준'),
  ('CTRL_cpu_up', '일부러 CPU를 늘림 (회전 창 40도)', '측정 도구 확인용. Pi에서 구별됨'), ('CTRL_acc_down', '일부러 지도 칸 25cm', '측정 도구 확인용. 정확도에서 구별됨')]),
 ('바퀴 회전 신뢰도 `odometry_rotation_weight` (원래 1e5)', 'E0', [
  ('E12b', '0', NO + '라이다가 벽을 못 볼 때 바퀴가 유일한 단서라 0은 쓰지 않음'), ('E12a', '1e2', SAME + '1e4와 차이 없음'), ('E12d', '1e3', SAME + '1e4와 차이 없음'),
  ('E12c', '**1e4**', OK + '차이 5mm 이내인 값 중 원래 값에 가깝고, 바로 옆에서 급히 나빠지지 않음'), ('E12e', '3e4', SAME + '이 주행에서는 가장 낮지만 바로 옆 1e5에서 급히 나빠짐')]),
 ('바퀴 이동 신뢰도 `odometry_translation_weight` (원래 1e5)', 'E12c', [
  ('E12c_E13a', '1e4', NO + '첫 바퀴 악화'), ('E12c_E13b', '1e3', NO + '첫 바퀴 악화')]),
 ('스캔 매칭의 방향 고집 `ceres_scan_matcher.rotation_weight` (원래 40)', 'E0', [
  ('E10a', '10, 원래 설정 위에서', SAME + '두 겹 벽을 없애지 못함'), ('E10b', '1, 원래 설정 위에서', SAME + '두 겹 벽을 없애지 못함')]),
 ('같은 값, `odometry_rotation_weight` 1e4 위에서', 'E12c', [
  ('E12c_E10a', '10', SAME + '좋아지지 않음'), ('E12c_E10b', '1', SAME + '좋아지지 않음')]),
 ('IMU `use_imu_data` (원래 false)', 'E0', [('E11', 'true', SAME + '첫 바퀴 회전 오차 5.57도 → 5.52도로 이득 없음')]),
 ('발행 주기 pose / submap / trajectory (원래 0.005 / 0.3 / 0.03초)', 'B1', [
  ('E1', '0.02 / 0.5 / 0.1초, 원래 설정 위에서', 'B1 위의 결과로 판정'), ('B1_E1', '**0.02 / 0.5 / 0.1초**', OK + '정확도 같음, 원래 설정에서 Pi CPU 9% 감소')]),
 ('실시간 스캔 매칭 (원래 켬, 0.1m / 20도)', 'B1', [
  ('E2a', '끔', NO + '오차가 약 1m'), ('E2b', '0.05m / 10도, 원래 설정 위에서', 'B1 위의 결과로 판정'), ('B1_E2b', '**0.05m / 10도**', OK + '정확도 같음, Pi CPU 4% 감소')]),
 ('스캔을 넣는 회전 간격 `motion_filter.max_angle_radians` (원래 0.1도)', 'B1', [
  ('E3a', '0.5도, 원래 설정 위에서', '참고. 원래 설정의 결함과 섞임'), ('E3b', '1.0도, 원래 설정 위에서', '참고. 원래 설정의 결함과 섞임'),
  ('B1_E3_02', '0.2도', SAME + '첫 바퀴 조금 악화'), ('B1_E3_03', '0.3도', SAME + '첫 바퀴 조금 악화'), ('B1_E3_05', '0.5도', NO + '첫 바퀴 5mm 넘게 악화'), ('B1_E3_10', '1.0도', SAME + 'CPU는 줄지만 조합에 넣지 않음')]),
 ('계산 스레드 (원래 최적화 7개, 뒤쪽 4개)', 'B1', [
  ('E4a', '최적화 2개, 원래 설정 위에서', SAME + '차이 없음'), ('E4b', '뒤쪽 2개, 원래 설정 위에서', SAME + 'Pi CPU 차이 없음'), ('B1_E4a', '최적화 2개', SAME + '차이 없음'), ('B1_E4b', '뒤쪽 2개', SAME + '차이 없음')]),
 ('위치 보정 주기 `optimize_every_n_nodes` (원래 90)', 'B1', [
  ('E8', '0 (보정 끔)', '진단용. 3바퀴 Pi 오차 16 → 41mm'), ('E5a', '120, 원래 설정 위에서', '참고. 원래 설정의 결함과 섞임'), ('B1_E5a', '120', SAME + 'CPU 이득 없음')]),
 ('맞춰 보는 비율 `sampling_ratio` (원래 0.3)', 'B1', [
  ('E5b', '0.2, 원래 설정 위에서', '참고. 원래 설정의 결함과 섞임'), ('B1_E5b', '0.2', 'Pi CPU 19% 감소, 정확도 유지. 더 낮은 값으로 이어서 시험'), ('B1_E5b_01', '0.1', 'Pi CPU 37% 감소, 정확도 기준 안. 조합에서 다시 판정')]),
 ('맞춰 볼 조각의 거리 `max_constraint_distance` (원래 15m)', 'B1', [
  ('B1_E14_03', '3m', SAME + '정확도 유지, CPU 이득 없음'), ('B1_E14_02', '2m', NO + '첫 바퀴 5mm 넘게 악화')]),
 ('옛 지도 조각 지우기 `overlapping_submaps_trimmer_2d` (원래 없음)', 'B1', [
  ('B1_E15', '1 / 2 / 5', NO + '지도에 빈 곳이 생김'), ('B1_E15b', '1 / 0.5 / 5', NO + '3바퀴 5mm 넘게 악화'), ('B1_E15c', '2 / 0.5 / 5', NO + '짧은 주행은 통과, 6바퀴에서 탈락')]),
 ('라이다 점 솎기 `voxel_filter_size` (원래 0.025m)', 'B1', [
  ('E6a', '0.05m, 원래 설정 위에서', '참고. 원래 설정의 결함과 섞임'), ('B1_E6a', '0.05m', SAME + '정확도 유지, Pi CPU 이득 6%로 작음')]),
 ('라이다 점 수 `adaptive_voxel_filter.min_num_points` (원래 200)', 'B1', [
  ('E6b', '100, 원래 설정 위에서', '참고. 원래 설정의 결함과 섞임'), ('B1_E6b', '**100**', OK + 'Pi CPU 29% 감소, 정확도 유지')]),
 ('지도 발행 주기 (원래 1초)', 'B1', [('E7', '2초, 원래 설정 위에서', SAME + 'Pi CPU 차이 없음'), ('B1_E7', '2초', SAME + '차이 없음')]),
 ('라이다 거리 `max_range` (원래 3.5m)', 'E0', [
  ('E9a', '8m', '복도 기록에서만 시험(오차 1.45m → 0.46m)'), ('E9b', '12m', '복도 기록에서만 시험(오차 1.45m → 0.14m)'), ('B1_E9b', '12m, B1 위에서', '복도 기록에서만 시험. **작은 경기장에서는 3.5m를 유지**')]),
 ('조합 1차', 'B1', [
  ('C1', 'B1 + 발행 주기 + 스캔 매칭 창', '이후 조합의 바탕. Pi CPU 11% 감소'), ('C2', 'C1 + 비율 0.1', '통과. Pi CPU 절반'), ('C3', 'C2 + 솎기 0.05m', SAME + 'Pi CPU가 거의 안 줄고 첫 바퀴 조금 악화'),
  ('C4', 'C2 + 점 100', '통과. 아래 조합으로 이어짐'), ('C5', 'C2 + 솎기 0.05m + 점 100', SAME + '솎기를 더해도 이득이 작음'),
  ('C2_S05', 'C1 + 비율 0.05', NO + '첫 바퀴 5mm 넘게 악화'), ('C2_P150', 'C2 + 점 150', NO + '점 150은 모두 탈락(원인 모름)'), ('C2_N120', 'C2 + 스캔 120장', '통과. 아래 조합으로 이어짐')]),
 ('조합 2차: 비율 S / 점 P / 조각당 스캔 N', 'B1', [(c, ' / '.join(x[1:] for x in c.split('_')[1:]).replace('05 /', '0.05 /', 1).replace('10 /', '0.10 /', 1).replace('15 /', '0.15 /', 1), v) for c, v in (
  ('G_S05_P100_N90', NO + '비율 0.05는 모두 탈락'), ('G_S05_P100_N120', NO + '비율 0.05는 모두 탈락'), ('G_S05_P150_N90', NO + '비율 0.05는 모두 탈락'), ('G_S05_P150_N120', NO + '비율 0.05는 모두 탈락'), ('G_S05_P200_N120', NO + '비율 0.05는 모두 탈락'),
  ('G_S10_P100_N120', '절약형. 짧은 주행 통과, 31분은 재지 않음'), ('G_S10_P150_N120', NO + '점 150은 모두 탈락(원인 모름)'), ('G_S15_P100_N90', '통과. 스캔 120장이 CPU가 더 적음'),
  ('G_S15_P100_N120', '균형형. 짧은 주행 통과, **31분에서 탈락**(없는 벽 44칸)'), ('G_S15_P150_N90', NO + '점 150은 모두 탈락(원인 모름)'), ('G_S15_P150_N120', NO + '점 150은 모두 탈락(원인 모름)'),
  ('G_S15_P200_N90', '통과. 스캔 120장이 CPU가 더 적음'), ('G_S15_P200_N120', '정확도형. 짧은 주행 통과, 31분은 재지 않음'))]),
 ('31분을 버티는 조합: 옛 조각 지우기 T2, T3', 'B1', [
  ('T2_S15', '2 / 0.5 / 5, 비율 0.15', NO + '31분 정확도 한계 초과'), ('T2_S30', '2 / 0.5 / 5, 비율 0.3', SAME + 'T3_S30보다 31분 오차가 큼'), ('T3_S15', '3 / 0.5 / 5, 비율 0.15', NO + '31분 정확도 한계 초과'),
  ('T3_S30', '**3 / 0.5 / 5, 비율 0.3**', '31분 통과, **Nav2 주행에서 탈락**(9회 중 3회 갇힘). 엉뚱한 벽에 맞춤')]),
 ('벽을 찾는 범위 `linear_search_window` (원래 7m)', 'B1', [
  ('T3_S30_W10', '**1m**, T3_S30 위에서', '창 1m는 **채택**(엉뚱한 맞춤 10~31%가 거의 사라짐). Pi 31분 통과한 이전 후보. 지도 칸과 지우는 기준은 뒤에 바꿈'), ('T3_S30_W05', '0.5m, T3_S30 위에서', SAME + '1m보다 나은 점이 없음'),
  ('T3_S15_W10', '1m, 비율 0.15', SAME + '비율 0.3보다 오차가 큼'), ('T3_S15_W05', '0.5m, 비율 0.15', SAME + '비율 0.3보다 오차가 큼'),
  ('G_S30_P100_N120', '7m, 옛 조각을 지우지 않음', '원인 확인용. 느린 회전에서 서쪽으로 14cm 밀림'), ('G_S15_P100_N120_W10', '1m, 옛 조각을 지우지 않음, 비율 0.15', '원인 확인용')]),
 ('CPU 한계 70%에서 다시 찾기', 'B1', [
  ('G_S30_P100_N120_W10', '옛 조각을 지우지 않음', SAME + '주행 중 오차에 이득 없음'), ('G_S30_P200_N120_W10', '점 200', SAME + '주행 중 오차 감소. 지도 칸 2.5cm와 함께 쓰면 추가 이득 없음'),
  ('G_S30_P100_N90_W10', '스캔 90장', SAME + '이득 없음'), ('G_S30_P100_N120_W10_E45', '보정 주기 45', SAME + '이득 없음'), ('G_S100_P100_N120_W10', '비율 1.0', SAME + '최종 궤적은 좋아지지만 주행 중 오차에 이득 없음'),
  ('G_S30_P100_N120_W10_R025', '지도 칸 2.5cm, 옛 조각을 지우지 않음', NO + '정확도는 같고, 31분 재생에서 CPU가 계속 늘어남'), ('T3_S30_W10_P200', '점 200, 옛 조각 지우기', SAME + '지도 칸 2.5cm보다 이득이 작음'),
  ('T3_S30_W10_R025', '지도 칸 2.5cm, 지우는 기준 0.5㎡', NO + '정확도는 좋지만 **실물 기록에서 한 번만 본 구석이 지도에서 사라짐**(지우는 기준 0.5㎡)'), ('T3a10_S30_W10_R025', '지도 칸 2.5cm, 지우는 기준 0.1㎡', SAME + '구석이 남고 정확도도 0.05와 차이 없음. 더 적게 지우는 0.05를 고름'), ('T3a05_S30_W10_R025', '**지도 칸 2.5cm, 지우는 기준 0.05㎡**', OK + '**최종 설정.** 구석이 남고 CPU가 늘지 않음'), ('G_S15_P100_N120_W10_R025', '지도 칸 2.5cm, 비율 0.15, 지우지 않음', SAME + '실물 기록에서만 확인. 지우지 않으면 긴 주행에서 CPU가 늘어남'),
  ('T3_S30_W10_R025_P200', '지도 칸 2.5cm + 점 200', SAME + '지도 칸 2.5cm만 바꾼 것과 같고 CPU가 더 듦')]),
]
if __name__ == '__main__':
    out = []
    for k, (title, base, rows) in enumerate(GROUPS, 1):
        out += [f'### {title}\n', f'비교 기준: `{base}`' + (' ("원래 설정 위에서"라고 적힌 줄은 `E0`)' if base == 'B1' and any(c[0] == 'E' for c, *_ in rows) else '') + '\n', HEAD] + [row(c, base, v, w) for c, v, w in rows] + ['', f'![설정별 지도](maps/{k:02d}.png)', '']
    left = [c for c in SPEC if c not in seen]; tried = [c for c in left if runs[c]]
    assert not tried, f'no verdict written for {tried}'
    out += [f'만들었지만 돌리지 않은 설정 {len(left)}개: ' + ', '.join(f'`{c}`' for c in left), '']
    print(f'설정 {len(seen)}개, 실행 {sum(sum(map(len, r.values())) for r in runs.values())}회.\n'); print('\n'.join(out))
