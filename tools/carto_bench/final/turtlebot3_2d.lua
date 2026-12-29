-- Copyright 2016 The Cartographer Authors
--
-- Licensed under the Apache License, Version 2.0 (the "License");
-- you may not use this file except in compliance with the License.
-- You may obtain a copy of the License at
--
--      http://www.apache.org/licenses/LICENSE-2.0
--
-- Unless required by applicable law or agreed to in writing, software
-- distributed under the License is distributed on an "AS IS" BASIS,
-- WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
-- See the License for the specific language governing permissions and
-- limitations under the License.

-- /* Author: Darby Lim */

-- ============================================================
-- Raspberry Pi 4 Model B - Cartographer 2D SLAM
-- On-Device Optimization Configuration
--
-- 기존 설정값(Baseline)을 유지하고 파라미터별 설명을 추가함.
-- 주석에 명시된 튜닝 후보는 실험용이며 검증된 최적값이 아님.
--
-- 최적화 목표:
--   1. CPU 연산량 감소
--   2. 메모리 사용량 감소
--   3. ROS 2 통신 오버헤드 감소
--   4. SLAM 실시간성 확보
--   5. 지도 및 위치 추정 정확도 유지
-- ============================================================


-- ============================================================
-- 1. 기본 설정 파일 로드
-- ============================================================

-- Map Builder 기본 설정
-- Pose Graph, 백그라운드 스레드 등 전역 지도 생성 설정
include "map_builder.lua"

-- Trajectory Builder 기본 설정
-- Scan Matching, Voxel Filter, Submap 등 지역 지도 생성 설정
include "trajectory_builder.lua"


-- ============================================================
-- 2. ROS 2 및 Cartographer 인터페이스 설정
-- ============================================================

options = {
  map_builder = MAP_BUILDER,
  trajectory_builder = TRAJECTORY_BUILDER,

  -- ----------------------------------------------------------
  -- TF 좌표계 설정
  -- ----------------------------------------------------------

  -- SLAM으로 생성되는 전역 지도 좌표계
  map_frame = "map",

  -- Cartographer가 로봇의 위치와 자세를 추적하는 기준 좌표계
  -- IMU를 사용하지 않더라도 해당 프레임의 TF는 필요함
  tracking_frame = "imu_link",

  -- Cartographer가 위치 추정 결과를 발행하는 대상 좌표계
  -- 현재 구성에서는 map -> odom TF를 발행
  published_frame = "odom",

  -- Odometry 좌표계 이름
  odom_frame = "odom",

  -- Cartographer 자체 Odometry 좌표계 제공 여부
  -- false: 외부 Wheel Odometry 시스템에서 odom TF를 제공
  provide_odom_frame = false,

  -- 위치 및 자세 추정 결과를 2D 평면으로 투영
  -- Z축, Roll, Pitch 성분을 제거하고 X, Y, Yaw 중심으로 표현
  publish_frame_projected_to_2d = true,


  -- ----------------------------------------------------------
  -- 센서 사용 설정
  -- ----------------------------------------------------------

  -- Wheel Odometry 데이터 사용 여부
  -- Scan Matching의 초기 위치 예측에 활용
  -- 정확한 Odometry는 Scan Matching 탐색 부담을 줄이는 데 유리함
  use_odometry = true,

  -- GPS/GNSS 데이터 사용 여부
  use_nav_sat = false,

  -- 외부 Landmark 데이터 사용 여부
  use_landmarks = false,

  -- 사용하는 LaserScan 센서 개수
  -- 현재 COIN D4 LiDAR 1개 사용
  num_laser_scans = 1,

  -- MultiEchoLaserScan 센서 개수
  num_multi_echo_laser_scans = 0,

  -- 하나의 LaserScan 메시지를 몇 개의 구간으로 나눌지 설정
  -- 값을 증가시키면 시간적으로 세분화된 센서 처리가 가능하지만
  -- 데이터 처리 오버헤드가 증가할 수 있음
  num_subdivisions_per_laser_scan = 1,

  -- PointCloud2 센서 개수
  num_point_clouds = 0,


  -- ----------------------------------------------------------
  -- TF Lookup 설정
  -- ----------------------------------------------------------

  -- 필요한 TF 좌표 변환을 조회할 때 허용하는 최대 대기 시간
  -- 단위: 초
  -- 현재: 0.2초 = 200ms
  --
  -- 너무 작으면 TF 조회 실패 가능성이 증가하고,
  -- 너무 크면 TF가 누락되었을 때 처리 지연이 증가할 수 있음
  lookup_transform_timeout_sec = 0.2,


  -- ----------------------------------------------------------
  -- ROS 2 메시지 발행 주기
  -- ----------------------------------------------------------

  -- [최적화 대상] Submap 목록 발행 주기
  -- 현재: 0.5초 = 2Hz (원래 0.3초)
  --
  -- Submap의 위치 및 상태 정보를 외부 노드에 발행하는 주기
  -- 실제 Submap 내부의 지도 업데이트 주기는 아님
  --
  -- 값을 증가시키면:
  --   장점: 메시지 생성 및 통신 오버헤드 감소
  --   단점: RViz 및 지도 시각화 갱신 지연
  --
  -- 튜닝 후보: 0.3 / 0.5 / 1.0 / 2.0
  -- 적용 이유: 발행 횟수만 줄여 CPU를 아낌. 시험에서 정확도 변화 없음
  submap_publish_period_sec = 0.5,

  -- [최적화 대상] 로봇 Pose 및 TF 발행 주기
  -- 현재: 0.02초 = 50Hz (원래 0.005초 = 200Hz)
  --
  -- 추정된 로봇의 위치와 자세를 ROS 시스템에 발행하는 주기
  -- Scan Matching 자체의 실행 주기와는 다름
  --
  -- 값을 증가시키면:
  --   장점: Pose Extrapolation, TF 발행, 통신 부하 감소
  --   단점: 위치 정보 갱신 빈도 감소
  --
  -- 0.005초 = 200Hz
  -- 0.010초 = 100Hz
  -- 0.020초 =  50Hz
  -- 0.050초 =  20Hz
  -- 0.100초 =  10Hz
  --
  -- Raspberry Pi 4B 초기 튜닝 후보: 0.02
  -- Nav2의 TF 요구사항 및 제어 주기를 함께 고려해야 함
  -- 적용 이유: 발행 횟수만 줄여 CPU를 아낌. 시험에서 정확도 변화 없음
  pose_publish_period_sec = 0.02,

  -- [최적화 대상] Trajectory 시각화 데이터 발행 주기
  -- 현재: 0.1초 = 10Hz (원래 0.03초)
  --
  -- 로봇이 이동한 경로 및 Trajectory Node 정보를 발행
  -- 실제 Trajectory Node 생성 빈도와는 다름
  --
  -- 값을 증가시키면:
  --   장점: 경로 메시지 생성 및 시각화 부하 감소
  --   단점: 경로 시각화 갱신 속도 감소
  --
  -- 튜닝 후보: 0.03 / 0.1 / 0.2 / 0.5 / 1.0
  -- 적용 이유: 경로 표시용이라 정확도와 무관함. 발행 부하만 줄임
  trajectory_publish_period_sec = 0.1,


  -- ----------------------------------------------------------
  -- 센서 데이터 샘플링 설정
  -- ----------------------------------------------------------

  -- [최적화 대상] LiDAR 메시지 샘플링 비율
  --
  -- 1.0 = 전체 메시지 사용
  -- 0.8 = 약 80% 메시지 사용
  -- 0.5 = 약 50% 메시지 사용
  --
  -- LiDAR가 10Hz인 경우 평균적으로:
  --   1.0 -> 10Hz
  --   0.8 ->  8Hz
  --   0.5 ->  5Hz
  --
  -- 개별 LaserScan 내부 포인트를 제거하는 것이 아니라
  -- LaserScan 메시지 단위로 입력 데이터를 선택함
  --
  -- 값을 감소시키면:
  --   장점: 센서 처리 및 Scan Matching 연산량 감소
  --   단점: 빠른 이동 및 회전 시 위치 추정 정확도 저하 가능
  --
  -- LiDAR 드라이버의 실제 발행 주파수는 변경되지 않음
  --
  -- 튜닝 후보: 1.0 / 0.8 / 0.6 / 0.5
  rangefinder_sampling_ratio = 1.,

  -- Wheel Odometry 메시지 사용 비율
  -- 위치 예측 정확도 유지를 위해 초기에는 1.0 유지 권장
  odometry_sampling_ratio = 1.,

  -- GPS 등 고정 좌표계 위치 데이터 사용 비율
  fixed_frame_pose_sampling_ratio = 1.,

  -- IMU 메시지 사용 비율
  -- use_imu_data가 false이면 2D SLAM에서 IMU를 사용하지 않음
  imu_sampling_ratio = 1.,

  -- Landmark 메시지 사용 비율
  landmarks_sampling_ratio = 1.,
}


-- ============================================================
-- 3. Map Builder 및 CPU 스레드 설정
-- ============================================================

-- 2D SLAM 활성화
-- 3D Point Cloud 기반 SLAM이 아닌 2D LiDAR 기반 SLAM 수행
MAP_BUILDER.use_trajectory_builder_2d = true

-- [추가 최적화 대상] 백그라운드 작업 스레드 개수
--
-- Raspberry Pi 4B:
--   CPU: ARM Cortex-A72
--   Physical Core: 4
--   Hardware Thread: 4
--
-- Constraint Builder 등 백그라운드 작업에 사용하는 스레드 수
-- Cartographer 프로세스 전체의 스레드 개수를 의미하지 않음
--
-- 스레드 수가 많으면 병렬 처리량이 증가할 수 있지만,
-- Local SLAM, LiDAR Driver, Nav2와 CPU 자원 경쟁이 발생할 수 있음
--
-- 튜닝 후보: 1 / 2 / 3 / 4
-- 초기 실험 후보: 2
--
-- MAP_BUILDER.num_background_threads = 2


-- ============================================================
-- 4. LiDAR 거리 필터링
-- ============================================================

-- [최적화 대상] 최소 유효 측정 거리
-- 단위: m
-- 현재: 0.12m = 12cm
--
-- 해당 거리보다 가까운 측정값은 SLAM에서 제외
-- 로봇 본체 및 센서 근거리 노이즈 제거에 활용
--
-- 너무 크게 설정하면 가까운 장애물 정보가 손실될 수 있음
--
-- 튜닝 후보: 0.05 / 0.12 / 0.15 / 0.2
TRAJECTORY_BUILDER_2D.min_range = 0.12


-- [최적화 대상] 최대 유효 장애물 측정 거리
-- 단위: m
-- 현재: 3.5m
--
-- 해당 거리 이내의 측정값을 장애물 관측에 사용
-- 해당 거리를 초과한 입력은 Miss Ray로 처리될 수 있음
--
-- 값을 감소시키면:
--   장점: 유효 장애물 포인트 및 지도 탐색 범위 감소 가능
--   단점: 먼 벽과 환경 특징점 손실
--
-- LiDAR Driver의 LaserScan.range_max와는 별도의 설정
-- Driver에서 제거한 데이터는 Cartographer에서 복구할 수 없음
--
-- COIN D4 Driver 기존 설정: 12.0m
-- Cartographer 기존 설정: 3.5m
--
-- 튜닝 후보: 2.0 / 2.5 / 3.0 / 3.5 / 5.0
TRAJECTORY_BUILDER_2D.max_range = 3.5


-- [최적화 대상] Miss Ray 처리 거리
-- 단위: m
-- 현재: 3.0m
--
-- 최대 측정 거리를 초과한 유효 입력 등을 Miss Ray로 처리할 때
-- Free Space 업데이트에 사용하는 거리
--
-- 값을 감소시키면:
--   장점: Ray Casting 및 Grid Cell 접근량 감소 가능
--   단점: 빈 공간에 대한 지도 정보 감소
--
-- max_range와 함께 조절하는 것이 좋음
-- Driver에서 이미 제외한 측정값에는 적용되지 않을 수 있음
--
-- 튜닝 후보: 1.5 / 2.0 / 2.5 / 3.0
TRAJECTORY_BUILDER_2D.missing_data_ray_length = 3.


-- IMU 데이터 사용 여부
-- false: IMU 없이 LiDAR와 Wheel Odometry 중심으로 위치 추정
-- true: IMU 데이터를 위치 및 자세 추정에 활용
--
-- IMU 사용 여부는 단순 CPU 최적화보다
-- 센서 품질과 위치 추정 정확도를 기준으로 결정해야 함
TRAJECTORY_BUILDER_2D.use_imu_data = false


-- ============================================================
-- 5. Point Cloud 및 Voxel Filtering
-- ============================================================

-- [추가 최적화 대상] 고정 크기 Voxel Filter
-- 단위: m
--
-- 공간을 일정 크기의 Voxel로 나누고
-- 동일 공간에 존재하는 중복 포인트를 줄이는 필터
--
-- 값을 증가시키면:
--   장점: 포인트 수, Scan Matching 연산량 감소
--   단점: 작은 장애물 및 세밀한 환경 특징 손실 가능
--
-- 튜닝 후보: 0.025 / 0.05 / 0.075 / 0.1
--
-- TRAJECTORY_BUILDER_2D.voxel_filter_size = 0.05


-- [추가 최적화 대상] Adaptive Voxel Filter 최대 크기
-- 단위: m
--
-- 포인트 수에 따라 Voxel 크기를 적응적으로 조절할 때
-- 사용할 수 있는 최대 Voxel 크기
--
-- 튜닝 후보: 0.2 / 0.3 / 0.5 / 0.7
--
-- TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_length = 0.5


-- [추가 최적화 대상] Adaptive Voxel Filter 최소 목표 포인트 수
--
-- 필터링 이후 유지하려는 최소 포인트 수
-- 입력 포인트가 부족하면 해당 개수를 보장할 수 없음
--
-- 값을 감소시키면 더 강한 다운샘플링이 가능함
--
-- 튜닝 후보: 50 / 100 / 150 / 200
--
-- 적용 이유: 기본값 200의 절반만 써도 정확도가 유지되고 SLAM CPU가 약 20% 줄어듦
TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.min_num_points = 100


-- [추가 최적화 대상] Scan Matching용 포인트 최대 거리
-- 단위: m
--
-- Adaptive Voxel Filter에서 사용하는 최대 포인트 거리
-- Local SLAM의 max_range와는 별도의 필터링 설정
--
-- TRAJECTORY_BUILDER_2D.adaptive_voxel_filter.max_range = 3.5


-- ============================================================
-- 6. Local SLAM - Scan Matching
-- ============================================================

-- [핵심 최적화 대상] Online Correlative Scan Matching
--
-- Wheel Odometry 및 이전 SLAM 결과를 이용해 예측한 위치 주변에서
-- X, Y, Yaw 후보를 탐색하고 현재 LiDAR Scan과 Submap을 비교
--
-- 개념적 연산 복잡도:
--
--   Cost ∝ Nx * Ny * Ntheta * Npoints
--
--   Nx      : X축 위치 탐색 후보 수
--   Ny      : Y축 위치 탐색 후보 수
--   Ntheta  : 회전각 탐색 후보 수
--   Npoints : LiDAR 포인트 수
--
-- true:
--   장점: 초기 위치 예측 오차에 강건함
--   단점: 추가적인 후보 탐색 및 CPU 연산 발생
--
-- false:
--   장점: Correlative Scan Matching 연산 제거
--   단점: Odometry 오차 및 바퀴 미끄러짐에 민감해질 수 있음
--
-- false로 설정해도 Ceres Scan Matching은 계속 수행됨
--
-- Raspberry Pi 4B에서 우선적으로 비교 실험할 파라미터
-- 튜닝 후보: true / false
TRAJECTORY_BUILDER_2D.use_online_correlative_scan_matching = true


-- [추가 최적화 대상] Correlative Scan Matching 선형 탐색 범위
-- 단위: m
--
-- 예측 위치 주변에서 X, Y 방향으로 탐색하는 범위
--
-- 값을 감소시키면:
--   장점: 위치 탐색 후보 수 감소
--   단점: 큰 위치 예측 오차를 보정하지 못할 수 있음
--
-- use_online_correlative_scan_matching = true일 때 의미가 있음
--
-- 튜닝 후보: 0.03 / 0.05 / 0.1 / 0.2
--
-- 적용 이유: 최고 0.2m/s로 10Hz 스캔 사이에 2cm만 움직이므로 기본값 0.1m의 절반이면 충분함
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.linear_search_window = 0.05


-- [추가 최적화 대상] Correlative Scan Matching 회전 탐색 범위
-- 단위: radian
--
-- 예측 자세 주변에서 회전 방향으로 탐색하는 범위
--
-- 값을 감소시키면:
--   장점: 회전 탐색 후보 수 감소
--   단점: 급회전 및 회전 예측 오차 대응 능력 저하
--
-- 튜닝 후보: 5 / 10 / 15 / 20도
--
-- 적용 이유: 기본값 20도의 절반. 회전 구간이 있는 시험 주행에서 정확도 변화 없음
TRAJECTORY_BUILDER_2D.real_time_correlative_scan_matcher.angular_search_window = math.rad(10.0)


-- [추가 최적화 대상] Ceres Scan Matching 최대 반복 횟수
--
-- 비선형 최적화를 통해 LiDAR Scan과 Submap이
-- 가장 잘 일치하는 위치와 자세를 계산하는 최대 반복 횟수
--
-- 값을 감소시키면:
--   장점: 최대 연산 시간 제한
--   단점: 최적화 수렴 전에 종료될 가능성 증가
--
-- 최대 반복 횟수이며 실제 반복 횟수는 더 적을 수 있음
--
-- 튜닝 후보: 5 / 10 / 15 / 20
--
-- TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.max_num_iterations = 15


-- [추가 최적화 대상] Ceres Scan Matching 스레드 수
--
-- Local SLAM 최적화에 사용하는 Ceres Solver 스레드 설정
-- MAP_BUILDER.num_background_threads와는 별도의 설정
--
-- 튜닝 후보: 1 / 2
--
-- TRAJECTORY_BUILDER_2D.ceres_scan_matcher.ceres_solver_options.num_threads = 1


-- ============================================================
-- 7. Motion Filter - 중복 지도 삽입 제거
-- ============================================================

-- Motion Filter는 다음 세 가지 조건을 함께 사용함
--
--   1. 마지막 삽입 이후 경과 시간
--   2. 마지막 삽입 위치로부터 이동 거리
--   3. 마지막 삽입 자세로부터 회전 변화량
--
-- 세 조건이 모두 임계값 이내이면 유사한 Scan으로 판단하여
-- Submap 삽입 및 Trajectory Node 생성을 생략함
--
-- 하나라도 임계값을 초과하면 새로운 삽입 대상으로 처리함
--
-- 주의:
-- Motion Filter는 Local Scan Matching 이후에 적용되므로
-- Scan Matching 자체의 호출 횟수를 직접 감소시키지는 않음


-- [추가 최적화 대상] 시간 변화 임계값
-- 단위: 초
--
-- 마지막 지도 삽입 이후 허용하는 시간 간격
--
-- 값을 증가시키면 정지 상태 또는 저속 주행 중
-- 시간 조건으로 발생하는 중복 삽입을 줄일 수 있음
--
-- 튜닝 후보: 0.5 / 1.0 / 2.0 / 5.0
--
-- TRAJECTORY_BUILDER_2D.motion_filter.max_time_seconds = 1.0


-- [추가 최적화 대상] 이동 거리 임계값
-- 단위: m
--
-- 마지막 지도 삽입 위치로부터의 이동 거리 기준
--
-- 값을 증가시키면:
--   장점: 지도 삽입 및 Trajectory Node 생성량 감소
--   단점: 지도 관측 밀도 감소
--
-- 튜닝 후보: 0.05 / 0.1 / 0.15 / 0.2
--
-- TRAJECTORY_BUILDER_2D.motion_filter.max_distance_meters = 0.15


-- [핵심 최적화 대상] 회전각 변화 임계값
-- 단위: radian
-- 현재: 0.1도
--
-- 마지막 지도 삽입 자세로부터 회전 변화량을 판단하는 기준
--
-- 0.1도는 매우 작은 각도이므로 미세한 회전이나
-- 위치 추정 노이즈에도 새로운 지도 삽입이 발생할 수 있음
--
-- 값을 증가시키면:
--   장점:
--     - 중복 Submap 삽입 감소
--     - Trajectory Node 생성량 감소
--     - Pose Graph 제약조건 탐색량 감소
--     - 장시간 매핑 시 메모리 사용량 감소 가능
--
--   단점:
--     - 회전 구간에서 지도 관측 밀도 감소
--     - 과도하게 증가시키면 지도 품질 저하 가능
--
-- 튜닝 후보: 0.1 / 0.5 / 1.0 / 2.0 / 5.0도
-- Raspberry Pi 4B 초기 실험 후보: 1.0도
TRAJECTORY_BUILDER_2D.motion_filter.max_angle_radians = math.rad(0.1)


-- ============================================================
-- 8. Submap 및 Occupancy Grid 설정
-- ============================================================

-- [추가 최적화 대상] Submap 지도 해상도
-- 단위: m/cell
--
-- 0.025m = 2.5cm
-- 0.050m = 5.0cm
-- 0.100m = 10.0cm
--
-- 1m²당 Grid Cell 개수:
--   2.5cm -> 1600개
--   5.0cm ->  400개
--   7.5cm -> 약 178개
--   10cm  ->  100개
--
-- Grid Cell 개수 ∝ 1 / resolution²
--
-- 5cm에서 10cm로 변경하면 동일 면적의 셀 개수는 75% 감소
-- 단, 전체 CPU 및 메모리 사용량이 75% 감소하는 것은 아님
--
-- 값을 증가시키면:
--   장점: Grid Cell 접근량 및 지도 메모리 감소 가능
--   단점: 지도 공간 해상도 및 위치 추정 품질 저하 가능
--
-- 튜닝 후보: 0.025 / 0.05 / 0.075 / 0.1
--
-- 적용 이유: 5cm보다 벽 위치 오차(7mm -> 2mm)와 주행 중 위치 오차가 작음. 늘어난 CPU는 Pi 한계 70% 안
-- 주의: 지도를 내보내는 cartographer.launch.py도 resolution:=0.025로 실행해야 얇은 벽이 흐려지지 않음
TRAJECTORY_BUILDER_2D.submaps.grid_options_2d.resolution = 0.025


-- [추가 최적화 대상] Submap 구성에 사용하는 Range Data 개수
--
-- 새로운 Submap을 생성하는 기준이 되는 삽입 횟수
-- 실제로는 인접 Submap 간 중첩을 유지하는 구조를 사용함
--
-- 일반적인 Cartographer 2D 구현에서는
-- N회 삽입을 기준으로 다음 Submap을 생성하고
-- 각 Submap은 총 2N회 삽입 후 완료됨
--
-- 값을 증가시키면:
--   장점: 동일한 삽입 횟수 대비 Submap 생성 개수 감소
--   단점: 개별 Submap 크기 및 처리 비용 증가 가능
--
-- 값을 감소시키면:
--   장점: 작은 단위의 지역 지도 생성
--   단점: Submap 개수 및 제약조건 탐색 부담 증가 가능
--
-- 튜닝 후보: 45 / 60 / 90 / 120
--
-- 적용 이유: 기본값 90보다 submap이 적게 생겨 배경 계산이 줄어듦
TRAJECTORY_BUILDER_2D.submaps.num_range_data = 120


-- ============================================================
-- 9. Global SLAM - Constraint Builder
-- ============================================================

-- [정확도 중심] 제약조건 생성 최소 Scan Matching 점수
-- 현재: 0.65
--
-- Trajectory Node와 Submap 사이의 매칭 점수가
-- 해당 임계값을 초과할 때 제약조건 생성 후보로 인정함
--
-- Loop Closure 및 누적 위치 오차 보정에 영향을 줌
--
-- 0.65는 위치 정확도가 65%라는 의미가 아님
-- 알고리즘 내부의 Scan Matching 점수 임계값임
--
-- 값을 증가시키면:
--   장점: 잘못된 제약조건 생성 가능성 감소
--   단점: 정상적인 Loop Closure 누락 가능
--
-- 값을 감소시키면:
--   장점: 더 많은 제약조건 후보 허용
--   단점: 잘못된 Loop Closure 및 지도 왜곡 가능
--
-- CPU 최적화보다 지도 정확도를 기준으로 조절할 것
-- 초기 최적화 실험에서는 기존값 유지 권장
--
-- 튜닝 후보: 0.55 / 0.6 / 0.65 / 0.7 / 0.75
POSE_GRAPH.constraint_builder.min_score = 0.65


-- [정확도 중심] 전역 위치 탐색 최소 매칭 점수
-- 현재: 0.7
--
-- Global Localization 방식의 제약조건 탐색에서
-- 요구하는 최소 Scan Matching 점수
--
-- 일반적인 지역 탐색보다 넓은 탐색 범위를 사용하는 경우
-- 잘못된 위치 매칭을 방지하기 위해 활용
--
-- 튜닝 후보: 0.6 / 0.65 / 0.7 / 0.75 / 0.8
POSE_GRAPH.constraint_builder.global_localization_min_score = 0.7


-- [추가 최적화 대상] Constraint Builder 샘플링 비율
--
-- 지역 제약조건 탐색 후보 중 실제 계산할 비율을 조절
--
-- 1.0 = 전체 후보 사용
-- 0.3 = 약 30% 후보 사용
-- 0.1 = 약 10% 후보 사용
--
-- 값을 감소시키면:
--   장점: 백그라운드 제약조건 탐색 연산량 감소
--   단점: 정상적인 Loop Closure 탐색 기회 감소
--
-- 튜닝 후보: 0.1 / 0.2 / 0.3 / 0.5
--
-- POSE_GRAPH.constraint_builder.sampling_ratio = 0.2


-- [추가 최적화 대상] 지역 제약조건 최대 탐색 거리
-- 단위: m
--
-- Trajectory Node와 Submap 사이의 상대 위치를 기준으로
-- 지역 제약조건 탐색을 수행할 최대 거리
--
-- LiDAR의 최대 측정 거리와는 다른 개념임
--
-- 값을 감소시키면:
--   장점: 제약조건 탐색 대상 감소
--   단점: 누적 위치 오차가 큰 경우 Loop Closure 누락 가능
--
-- 튜닝 후보: 5.0 / 8.0 / 10.0 / 15.0
--
-- POSE_GRAPH.constraint_builder.max_constraint_distance = 8.0


-- [정확도 중심] Loop Closure를 찾는 범위
-- 단위: m, 기본값: 7.0
--
-- 적용 이유: 경기장 반쪽끼리 모양이 비슷해, 기본값에서는 맞춤의 10~31%가
-- 약 2.2m 떨어진 엉뚱한 벽에 맞음. 1.0m로 줄이면 사라지고 CPU도 줄어듦
-- 주의: 위치가 1m 넘게 틀어지면(로봇을 들어 옮긴 경우 등) 스스로 되돌아오지 못함.
--       이때는 Cartographer를 다시 시작해야 함
POSE_GRAPH.constraint_builder.fast_correlative_scan_matcher.linear_search_window = 1.0


-- ============================================================
-- 10. Global SLAM - Pose Graph Optimization
-- ============================================================

-- [핵심 최적화 대상] Pose Graph 최적화 실행 주기
-- 단위: Trajectory Node 개수
--
-- 지정된 개수의 Trajectory Node가 추가될 때마다
-- 주기적인 Pose Graph Optimization을 수행함
--
-- Pose Graph Optimization:
--   - 누적 위치 오차 보정
--   - Loop Closure 결과 반영
--   - Submap 및 Trajectory Node 위치 최적화
--
-- 값을 증가시키면:
--   장점: 전역 최적화 실행 빈도 감소
--   단점: 누적 오차 보정 지연
--   주의: 한 번의 최적화 비용은 증가할 수도 있음
--
-- 튜닝 후보: 60 / 90 / 120 / 180 / 240
--
-- 0으로 설정하면 주기적인 Pose Graph Optimization을 비활성화
-- 모든 Constraint Builder 작업이나 최종 최적화가
-- 비활성화되는 것은 아님
--
-- Local SLAM과 Global SLAM의 부하를 분리해서 분석할 때 활용
--
-- POSE_GRAPH.optimize_every_n_nodes = 0
-- POSE_GRAPH.optimize_every_n_nodes = 120


-- [추가 최적화 대상] Pose Graph 최적화 최대 반복 횟수
--
-- 전역 지도와 Trajectory의 위치 오차를 보정하기 위한
-- Ceres Solver의 최대 반복 횟수
--
-- 값을 감소시키면:
--   장점: 전역 최적화 최대 연산량 감소
--   단점: 최적화 수렴 품질 저하 가능
--
-- 튜닝 후보: 10 / 20 / 30 / 50
--
-- POSE_GRAPH.optimization_problem.ceres_solver_options.max_num_iterations = 30


-- [추가 최적화 대상] Pose Graph Ceres Solver 스레드 수
--
-- 전역 최적화 과정에서 사용하는 Solver 스레드 수
--
-- Raspberry Pi 4B는 4코어이므로
-- Local SLAM, LiDAR Driver, Nav2 등과의 CPU 경합을 고려해야 함
--
-- 튜닝 후보: 1 / 2 / 4
--
-- POSE_GRAPH.optimization_problem.ceres_solver_options.num_threads = 2



-- [정확도 중심] Pose Graph에서 휠 오돔의 회전을 믿는 정도
-- 적용 이유: 바퀴의 회전 오차가 커서 기본값 1e5보다 덜 믿게 함. 첫 바퀴 시험의 평균 오차 6.2cm -> 2.6cm
POSE_GRAPH.optimization_problem.odometry_rotation_weight = 1e4


-- [핵심 최적화 대상] 겹친 옛 submap과 그 노드를 지우는 기능
-- 적용 이유: 없으면 노드가 계속 쌓여 30분 주행에서 Pi 전체 CPU가 52%까지 늘어남. 넣으면 18% 이하로 유지됨
-- 주의: 최종 궤적에는 주행 끝부분의 노드만 남음
-- 주의: 새 submap이 덮지 못한 넓이가 min_covered_area(m²)보다 작으면 통째로 지움.
--       0.5로는 실물 기록에서 한 번만 본 구석이 지도에서 사라져 0.05로 낮춤
POSE_GRAPH.overlapping_submaps_trimmer_2d = {
  fresh_submaps_count = 3,
  min_covered_area = 0.05,
  min_added_submaps_count = 5,
}


-- ============================================================
-- 11. Raspberry Pi 4B 최적화 실험 가이드
-- ============================================================
--
-- EXP-00: Baseline
--   기존 설정 그대로 성능 측정
--
-- EXP-01: ROS 2 발행 오버헤드 최적화
--   pose_publish_period_sec       = 0.02
--   submap_publish_period_sec     = 0.5
--   trajectory_publish_period_sec = 0.1
--
-- EXP-02: Local SLAM 탐색 연산 최적화
--   use_online_correlative_scan_matching = false
--
-- EXP-03: Motion Filter 최적화
--   motion_filter.max_angle_radians = math.rad(1.0)
--
-- EXP-04: Point Cloud 최적화
--   voxel_filter_size = 0.05
--   adaptive_voxel_filter.min_num_points = 100
--
-- EXP-05: 센서 입력량 최적화
--   rangefinder_sampling_ratio = 0.8
--
-- EXP-06: 지도 해상도 최적화
--   submaps.grid_options_2d.resolution = 0.075
--
-- EXP-07: Global SLAM 최적화
--   optimize_every_n_nodes = 120
--   constraint_builder.sampling_ratio = 0.2
--
-- EXP-08: CPU 스레드 최적화
--   num_background_threads = 2
--
-- EXP-09: 최적 설정 통합 및 실제 로봇 주행 테스트
--
-- 각 실험에서는 가능한 한 하나의 파라미터만 변경하고,
-- 동일한 Rosbag 및 하드웨어 조건에서 최소 3회 반복 측정할 것
--
-- 주석 처리된 추가 파라미터는 include 파일의 기본값을 사용함
-- 실제 기본값은 설치된 Cartographer 버전의 설정 파일에서 확인
--
-- ============================================================
-- 12. 성능 측정 지표 (KPI)
-- ============================================================
--
-- [CPU]
--   - 전체 CPU 사용률 (%)
--   - 코어별 CPU 사용률 (%)
--   - 프로세스 및 스레드별 CPU 사용률 (%)
--   - CPU Cycles
--   - Instructions
--   - IPC (Instructions Per Cycle)
--   - Cache Miss Rate (%)
--   - Context Switch
--
-- [Memory]
--   - RSS Memory (MB)
--   - Peak Memory (MB)
--   - Swap 사용량 (MB)
--   - 시간에 따른 메모리 증가량
--
-- [Real-time Performance]
--   - Scan Matching Latency (ms)
--   - Local SLAM Latency (ms)
--   - P50 / P95 / P99 Latency (ms)
--   - Deadline Miss Rate (%)
--   - Sensor Processing Backlog
--   - TF 발행 주파수 (Hz)
--
-- [SLAM Accuracy]
--   - ATE RMSE (m)
--   - RPE Translation Error (m)
--   - RPE Rotation Error (deg)
--   - Loop Closure 성공률 (%)
--   - 출발점 복귀 위치 오차 (m)
--   - 지도 거리 및 형상 오차
--
-- [Hardware Stability]
--   - CPU Temperature (Celsius)
--   - CPU Clock Frequency (MHz)
--   - Thermal Throttling
--   - Under-voltage
--   - 장시간 연속 실행 안정성
--
-- ============================================================
-- 13. 초기 성능 목표 예시
-- ============================================================
--
-- Raspberry Pi 4B + 10Hz LiDAR + 소규모 실내 환경 가정
-- 실제 장비에서 측정한 결과가 아닌 교육용 목표값임
--
--   전체 CPU 평균 사용률    : 70% 이하
--   CPU 여유 자원           : 30% 이상
--   Local SLAM P95 Latency  : 80ms 이하
--   Scan 처리시간 예산      : 100ms
--   Deadline Miss Rate      : 1% 미만
--   CPU Temperature         : 75도 이하
--   Thermal Throttling      : 발생 없음
--   Swap 사용량             : 테스트 중 증가 없음
--   ATE RMSE                : 0.1m 이하
--   출발점 복귀 위치 오차   : 0.15m 이하
--   연속 실행 시간          : 30분 이상
--
-- 최종 목표:
-- 정확도 요구사항을 충족하면서 제한된 CPU 및 메모리 자원으로
-- 실시간 SLAM과 Navigation을 안정적으로 수행하는 것
--
-- ============================================================

return options