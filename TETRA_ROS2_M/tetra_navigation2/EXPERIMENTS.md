# Local planner 장애물 회피 실험 기록

기록기는 Nav2와 센서 토픽을 관찰합니다. 목표·속도·모터 명령은 보내지 않습니다.
RViz에서 목표를 보내면 목표 UUID마다 `run_001_...` 폴더를 만들고,
성공·실패·취소 시 결과를 저장합니다. 진행 중 런치를 종료하면 `interrupted`로 저장합니다.
`NavigateToPose`, `NavigateThroughPoses`를 지원합니다. 후자는 전체 경유점 주행이 한 실험입니다.

## 추천 실험 방법

1. 동일한 저장 지도, 시작 위치·방향, 목표, 장애물 위치·크기·재질을 사용합니다.
   3 cm 물체의 실제 높이는 자로 확인하고, 물체 ID와 배치를 `scenario`에 대응시킵니다.
2. DWB·MPPI·RPP를 번갈아 실행합니다. 초기 비교는 조건당 10회 정도로 시작하고,
   측정 분산을 본 뒤 반복 수를 늘립니다. 이는 통계적 검정력을 보장하는 횟수는 아닙니다.
3. 최고 속도, global planner, costmap, 센서 설정, 목표 허용 오차, 기록 옵션을 고정합니다.
   CPU 비교는 `use_composition:=false`로 통일하면 controller_server 프로세스를 분리해서 볼 수 있습니다.
4. 하나의 목표가 종료된 뒤 다음 목표를 보냅니다. 같은 조건의 `scenario` 이름을 유지합니다.
   실패·취소도 남겨 성공률에 포함하고, 무효 실험은 이유와 함께 별도 제외 표시합니다.
5. 저속 확인 주행 후 본 실험을 진행합니다. 영상 또는 관찰자로 실제 충돌 여부를 판정합니다.
   3 cm 물체는 범퍼에 닿지 않을 수 있으므로 범퍼 미검출만으로 무충돌이라고 판정하지 않습니다.

`tetra_slam_navigation.launch.py`는 기본으로 저장 지도(`my_map.yaml`)와 AMCL을 사용합니다.
`map_name:=파일명.yaml`로 maps/의 다른 지도를 선택하고 RViz에서 2D Pose Estimate를 지정합니다.
`slam:=true`로 실행한 통합 런치를 재시작하면 Cartographer도 재시작합니다. 지도 차이를 줄이려면 저장 지도에서
Nav2만 바꾸거나 Cartographer를 별도로 유지하고 `use_localization:=false`로 Nav2를 실행합니다.

## 기록하며 실행

bringup을 먼저 실행한 뒤 사용합니다. 아래 두 방식 중 하나를 선택합니다.

```bash
source ~/tetra_ws/install/setup.bash

# SLAM + Nav2 + RViz + 실험 기록
ros2 launch tetra_navigation2 tetra_slam_navigation.launch.py slam:=true \
  local_planner:=mppi record_experiment:=true \
  experiment_name:=depth_avoidance scenario:=box03cm_route01

# 같은 저장 지도에서 Nav2 + 실험 기록
ros2 launch tetra_navigation2 tetra_navigation.launch.py \
  map:=/절대경로/지도.yaml local_planner:=dwb record_experiment:=true \
  experiment_name:=depth_avoidance scenario:=box03cm_route01
```

일반 Nav2 런치의 RViz는 `ros2 launch tetra_navigation2 rviz_launch.py`로 엽니다.
`local_planner`만 `dwb`, `mppi`, `rpp`로 바꾸면 같은 이름의 실험 시리즈에 누적됩니다.
기록 활성화 여부와 세션 경로는 시작 로그의 `Experiment logs:`로 확인합니다.

| 런치 인자 | 기본값 | 의미 |
|---|---|---|
| `record_experiment` | `false` | `true`이면 자동 기록기 시작 |
| `experiment_name` | `obstacle_avoidance` | 실험 시리즈 / 상위 폴더 이름 |
| `scenario` | `default` | 장애물 배치·경로 조건 ID |
| `log_dir` | `~/tetra_experiments` | 로그 저장 루트 |
| `record_bag` | `true` | 선택한 원본 ROS 토픽도 rosbag2로 저장 |
| `record_raw_depth` | `false` | 원본 깊이 영상·점군을 추가 저장 |

CSV만 필요하면 `record_bag:=false`를 추가합니다. 기본 rosbag에는 `/odom`, `/scan`, `/tf`,
`/tf_static`, `/map`, 두 costmap, `/plan`, 처리된 깊이 장애물·clearing 점군, ground plane,
명령 속도, 범퍼·비상정지 원시값, Nav2 action 상태·feedback, ROS 로그·파라미터 변경이 들어갑니다.
원본 RGB 영상은 기본 기록 대상이 아닙니다.

bag은 파일당 512 MiB로 분할합니다. 이는 **총 저장 용량 제한이 아닙니다**.
저장 공간이 512 MiB 미만이면 bag 기록을 중지하고 이벤트를 남깁니다.
CSV 기록은 계속되므로 `rosbag_record.log`와 세션 이벤트를 확인하세요.
고밀도 원본 깊이를 저장하면 디스크 사용량과 CPU 부하가 커집니다. 비교할 실험끼리는 같은 옵션을 사용합니다.

## 자동 수집 지표와 정의

| 지표 / 필드 | 측정 방법 | 해석 |
|---|---|---|
| 결과 / `outcome` | Nav2 action 상태 | `succeeded`, `aborted`, `canceled` 구분 |
| 성공률 | 성공 / (성공 + 실패 + 취소) | 중단·부분 기록·목표 중첩·주행 중 설정 변경은 비교에서 제외 |
| 소요 시간 / `duration_s` | 목표 수락 stamp부터 종료 상태를 수신한 ROS 시각까지 | 상태 전달 지연이 포함되며 순수 제어기 실행 시간이 아님 |
| 이동 거리 / `path_length_m` | `/odom` 위치의 연속 변위 합 | 바퀴 odometry 기반. 외부 측위의 실제 이동 거리와 구분 |
| 평균 속도 / `mean_speed_mps` | 거리 / 유효 odometry 구간 시간 | 정지 구간 포함 |
| 경로 길이 비 / `path_length_ratio` | 이동 거리 / 처음 수신한 global plan 길이 | 최단 경로를 별도 검증한 SPL 지표가 아님 |
| 최소 여유 거리 / `*_clearance_min_m` | 장애물 XY 점에서 로봇 footprint 경계까지 거리 | lidar·depth·local costmap을 각각 저장. 로봇 중심 거리와 구분 |
| 정지 시간·횟수 | 속도 < 0.02 m/s, 회전 < 0.05 rad/s | 정지 시간은 누적, 정지 횟수는 1초 이상인 구간만 셈 |
| 회전 방향 전환 / `angular_direction_changes` | ±0.1 rad/s를 넘는 회전의 부호 변화 | 진동의 참고 지표이며 정상 선회도 포함 |
| 가속도·각가속도 RMS | 3 Hz 저역통과한 odometry 속도의 시간 차분 | IMU 실측 가속도가 아닌 추정치; 시간 가중 RMS |
| jerk RMS | 위 선형 가속도의 시간 차분 | 속도 잡음·필터 설정의 영향을 받음 |
| 경로 추종 오차 / `path_error_rms_m` | 로봇 위치와 최신 global plan 선분 사이의 최근접 거리 | 10 Hz 표본 RMS. 재계획 후 경로 기준으로 바뀜 |
| 복구 횟수 / `nav2_reported_recoveries` | 수신한 Nav2 feedback의 최대 복구 횟수 | feedback 미수신이면 빈칸 |
| 마지막 잔여 거리 / `final_distance_remaining_m` | 마지막으로 받은 Nav2 feedback 값 | 요청 목표까지의 실제 도착 위치 오차와 다름 |
| global plan 발행 수 | `/plan` 수신 횟수 | 동일 경로 재발행도 포함하므로 경로 변경 횟수와 다름 |
| 명령 주기 / `cmd_interval_*_s` | `/cmd_vel_raw` 수신 간격의 평균·최댓값 | wall clock 기준. 알고리즘 한 번의 계산 시간으로 해석하지 않음 |
| CPU·메모리 | 1초마다 프로세스 CPU 및 RSS 표본 | 프로세스 CPU는 코어 1개=100%; 100% 초과 가능 |
| 센서·odom 수신율 | 신선한 표본 또는 유효 odom 구간 비율 | 결측값을 0으로 채우지 않고 별도 기록 |

시계열은 기본 10 Hz로 저장하며 거리·가속도 적분은 수신한 odometry 전체를 사용합니다.
0.5초보다 긴 odom 간격이나 1.5 m/s를 넘는 비현실적 위치 변화(2 cm 여유)는 적분하지 않고
`odom_gaps`, `odom_jumps`에 기록합니다. 평균 경로 길이는 성공한 실험 중 odom 구간 수신율이
90% 이상이고 위치 점프가 없는 경우만 집계합니다.

여유 거리의 footprint는 현재 Nav2 설정에서 가져옵니다. TF는 **관측 취득 시각**으로 변환합니다.
TF가 늦게 도착하면 허용 시간 안에서 재시도하며 최신 시각 TF로 대체하지 않습니다.
local costmap은 lethal 값 100인 셀만 사용하고, 셀 중심 거리에서 반대각선을 빼 보수적으로 계산합니다.
inflation 비용이나 unknown 셀을 실제 물체로 세지 않습니다.
카메라와 라이다가 관측하지 못한 공간의 실제 최소 거리를 보장하는 값은 아닙니다.

`use_composition:=true`에서 CPU/RSS는 **Nav2 컨테이너 전체**입니다. 구성요소별 계산 시간은
기본 토픽만으로 분리할 수 없습니다. 정확한 제어기 계산 시간은 별도 tracing 또는 실행 구간 계측이 필요합니다.
장애물 출현부터 회피 반응까지의 지연, 인식 precision/recall도 장애물 ROI와 기준 출현 시각/정답이
있어야 합니다. 현재 기록기는 이런 값들을 추정해서 임의로 채우지 않습니다.

## 저장 파일

```text
~/tetra_experiments/depth_avoidance/<UTC시각_고유ID_알고리즘>/
  session.json                 # 기록 옵션·Git 상태·footprint·설정 해시
  launch_parameters.yaml       # 선택한 알고리즘의 시작 설정
  parameter_snapshots.json     # 실행 중 ROS 노드에서 읽은 실제 파라미터
  events.jsonl                 # 목표·설정 변경·사용자 마커·bag 상태
  summary.csv                  # 세션 내 종료된 실험 요약
  rosbag2/                     # 원본 토픽과 metadata.yaml
  rosbag_record.log
  run_001_<목표UUID>/
    metadata.json              # 시작 시각·지도 해시·시작 시 파라미터
    timeseries.csv             # SI 단위 열 이름, UTF-8 BOM
    events.jsonl
    summary.json / summary.csv
    parameters_at_finish.json
    annotations.json           # 사람이 판정한 충돌/제외 사유 (입력 후 생성)
```

실험 도중 시작된 기록, 주행 중 설정 변경, 동시에 여러 목표가 활성화된 경우는 품질 사유를 남깁니다.
관측 시작과 종료 시점의 지도 해시도 보존합니다. 서로 다른 지도·공통 설정·시나리오·CPU 범위·
bag 옵션·시계 종류의 실험은 하나의 비교 집계로 합치지 않습니다.
메타데이터만 있고 요약이 없는 비정상 종료 실험은 export에서 `incomplete`로 표시합니다.

## 실제 충돌 판정과 현장 메모

영상이나 관찰로 확인한 **실제 접촉 횟수**를 해당 run 폴더에 입력합니다.
0은 확인한 무충돌, 미입력은 미검토입니다. 자동 계산값은 수정하지 않습니다.

```bash
ros2 run tetra_navigation2 experiment_report label \
  /절대경로/run_001_목표UUID --collisions 0 --notes "영상 확인: 접촉 없음"

# 무효 실험은 이유와 함께 제외. 원본 데이터는 남습니다.
ros2 run tetra_navigation2 experiment_report label \
  /절대경로/run_002_목표UUID --exclude "실험 중 외부인이 경로에 진입"
```

`--clear-exclusion`으로 수동 제외를 해제할 수 있습니다. 모든 판정 변경은
`annotation_history.jsonl`에 추가됩니다. 보고서의 충돌률 분모는 사람이 검토한 완료 실험 수입니다.
범퍼 비트는 원시값으로 저장합니다. `bumper_active_mask=0`이 기본이므로 접촉 횟수로 자동 변환하지 않습니다.
장치의 비트와 눌림 극성을 실제로 확인한 뒤에만 `bumper_active_mask`, `bumper_active_high`를 설정합니다.

현장 메모는 다음처럼 시각과 함께 남길 수 있습니다. 수동 입력과 DDS 전달 지연이 있으므로
정밀 반응 시간의 기준 신호로 사용하지 않습니다.

```bash
ros2 topic pub --once /experiment/events std_msgs/msg/String "{data: 'obstacle_inserted'}"
```

## 엑셀 비교 보고서 생성

실험 종료 후 또는 충돌 판정 입력 후 실행합니다. 주행 중에는 별도의 Excel 계산을 실행하지 않는 편이 좋습니다.

```bash
source ~/tetra_ws/install/setup.bash
ros2 run tetra_navigation2 experiment_report export \
  --input ~/tetra_experiments/depth_avoidance --xlsx
```

`reports/<UTC시각>/`에 `runs.csv`, `comparison.csv`, `report.json`, `comparison.xlsx`가 생성됩니다.
CSV는 Excel에서 바로 열 수 있습니다. XLSX의 `Comparison`은 성공률·성공 시간 평균/표본 SD·
평균 경로·평균 최소 depth 여유·검토된 충돌률을, `Runs`는 원시 요약과 품질 정보를 제공합니다.
Excel 수식의 결과를 Python 집계 결과와 대조한 뒤 내보냅니다. 새 실험/판정을 추가하면 export를 다시 실행합니다.
Excel만 수정해도 원본 로그나 annotations 파일에는 반영되지 않습니다.

XLSX 변환은 현재 PC에 있는 `@oai/artifact-tool` 런타임을 사용합니다. 다른 PC에서는
`TETRA_ARTIFACT_RUNTIME`을 `bin/node`, `node_modules`가 들어 있는 런타임 디렉터리로 지정합니다.
이 런타임이 없어도 `--xlsx`를 생략하면 ROS/Python만으로 CSV·JSON 보고서를 생성할 수 있습니다.

## 검증 범위

알려진 속도·거리·footprint의 단위 테스트, 합성 action 상태를 통한 성공/실패/취소/중단 분류,
원본 rosbag 저장, 실제 Nav2 SLAM 통합 런치에서 기록기 실행을 확인합니다.
예제의 `data_kind=synthetic`은 파이프라인 검증 데이터이며 로봇의 회피 성능 실측 결과가 아닙니다.

ROS 인터페이스 근거: [Humble NavigateToPose action](https://github.com/ros-navigation/navigation2/blob/humble/nav2_msgs/action/NavigateToPose.action),
[ROS 2 action 상태 정의](https://github.com/ros2/rcl_interfaces/blob/humble/action_msgs/msg/GoalStatus.msg).
