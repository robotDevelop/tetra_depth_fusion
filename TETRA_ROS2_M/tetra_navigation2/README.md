# TETRA DS4-M Nav2 — ROS 2 Humble

A2M12 `/scan`과 D435 깊이 장애물을 전역·지역 costmap에 반영합니다.
기본 경로 계획기는 NavFn(Dijkstra)입니다. 지역 제어기는 런치의 `local_planner` 인자로
DWB(기본값), MPPI, Regulated Pure Pursuit(RPP) 중에서 선택합니다.

## 실행

먼저 카메라가 기본 활성화된 최신 bringup을 실행합니다. 이미 실행 중이던 이전 bringup은 재시작합니다.

```bash
source ~/tetra_ws/install/setup.bash
ros2 launch tetra_bringup tetra_bringup.launch.py use_rviz:=false
```

저장 지도 주행은 `ros2 launch tetra_navigation2 tetra_slam_navigation.launch.py`로 실행합니다.
기본 지도는 `maps/my_map.yaml`이며 `map_name:=파일명.yaml` 또는 `map:=/절대경로/지도.yaml`로 변경합니다.
기본 모드에서는 map_server + AMCL을 사용하며 Cartographer는 실행하지 않습니다.
RViz의 **2D Pose Estimate**로 지도에서 현재 로봇 위치와 방향을 지정한 뒤 목표를 보냅니다.
알고리즘 선택과 `record_experiment:=true`는 동일하게 사용할 수 있습니다.

새로 SLAM 중에 깊이 장애물 costmap까지 함께 사용하려면 다른 터미널에서 실행합니다.

```bash
source ~/tetra_ws/install/setup.bash
ros2 launch tetra_navigation2 tetra_slam_navigation.launch.py slam:=true
```

이 런치는 Cartographer, Nav2, 바닥 분리 노드, Nav2 RViz를 실행합니다.
Cartographer가 `/map`과 `map → odom`을 발행하고 AMCL·map_server는 실행하지 않습니다.
기존 Cartographer나 Nav2 실행이 있다면 종료한 뒤 사용해 중복 지도가 생기지 않게 합니다.
`use_rviz:=false`, `use_composition:=true`, `params_file:=...`도 사용할 수 있습니다.

Cartographer를 이미 별도로 실행하는 경우에는 Nav2만 연결할 수 있습니다.

```bash
ros2 launch tetra_navigation2 tetra_navigation.launch.py use_localization:=false
ros2 launch tetra_navigation2 rviz_launch.py
```

저장된 지도로 내비게이션할 때에도 같은 깊이 costmap이 적용됩니다.

```bash
ros2 launch tetra_navigation2 tetra_navigation.launch.py map:=/절대경로/지도.yaml
ros2 launch tetra_navigation2 rviz_launch.py
```

## Local planner 선택

bringup을 유지한 채 아래 명령 중 하나를 실행합니다. 알고리즘을 변경할 때는 실행 중인
Nav2 런치를 `Ctrl+C`로 종료한 뒤 새 명령으로 실행합니다.

```bash
# Cartographer + Nav2 + 깊이 장애물 처리 + RViz
ros2 launch tetra_navigation2 tetra_slam_navigation.launch.py slam:=true local_planner:=dwb
ros2 launch tetra_navigation2 tetra_slam_navigation.launch.py slam:=true local_planner:=mppi
ros2 launch tetra_navigation2 tetra_slam_navigation.launch.py slam:=true local_planner:=rpp
```

| 인자 | 실제 `FollowPath.plugin` | 튜닝할 파일 |
|---|---|---|
| `dwb` (기본) | `dwb_core::DWBLocalPlanner` | `params/navigation.yaml`의 `controller_server.ros__parameters.FollowPath` |
| `mppi` | `nav2_mppi_controller::MPPIController` | `params/controllers/mppi.yaml` |
| `rpp` | `nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController` | `params/controllers/rpp.yaml` |
| `custom` | `params_file`에 지정한 컨트롤러 설정 유지 | 사용자가 전달한 전체 Nav2 YAML |

일반 Nav2 런치에서도 같은 인자를 사용합니다.

```bash
# 동일한 저장 지도에서 비교
ros2 launch tetra_navigation2 tetra_navigation.launch.py map:=/절대경로/지도.yaml local_planner:=mppi

# 별도로 실행한 Cartographer를 유지하면서 Nav2만 교체
ros2 launch tetra_navigation2 tetra_navigation.launch.py use_localization:=false local_planner:=rpp

# 자신이 작성한 전체 Nav2 설정의 컨트롤러를 그대로 사용
ros2 launch tetra_navigation2 tetra_navigation.launch.py local_planner:=custom params_file:=/절대경로/실험설정.yaml
```

선택한 플러그인 이름은 시작 로그에 표시됩니다. 실행 중에는 다음 명령으로 확인·기록합니다.

```bash
ros2 param get /controller_server FollowPath.plugin
ros2 param dump /controller_server > controller_run.yaml
```

MPPI/RPP 선택은 공통 `params_file`의 **FollowPath 설정 전체만 교체**하고, 행동 트리의
`controller_id="FollowPath"`는 유지합니다. DWB는 기존 YAML의 DWB 튜닝값을 사용합니다.
global planner, goal/progress checker, 라이다·깊이 costmap, 바닥 분리, velocity smoother,
Collision Monitor 설정은 공통입니다. `use_composition:=true`에서도 같은 선택이 적용됩니다.
기본 제공 MPPI/RPP 설정 대신 전체 사용자 YAML의 FollowPath를 쓰려면 `local_planner:=custom`을 지정합니다.
기본 행동 트리를 사용할 때는 사용자 설정도 `FollowPath`라는 컨트롤러 ID를 유지하세요.

기존 velocity smoother의 출력 상한은 전진 **0.30 m/s**, 회전 **±1.0 rad/s**이며,
가속도 상한은 **0.5 m/s²**, **1.5 rad/s²**입니다. 알고리즘 내부의 목표 속도/샘플 제한과
최종 출력 제한은 구분해야 합니다. MPPI의 `model_dt=0.05`는 공통 제어 주기 20 Hz에 맞췄고,
예측 구간은 34단계 × 0.05초 = 1.7초입니다. 제어 주기를 바꾸면 MPPI 설정도 함께 확인하세요.
RPP의 `inflation_cost_scaling_factor=2.0`은 현재 local costmap의 inflation 설정과 일치시켜야 합니다.

이 프로파일들은 비교 실험을 시작하기 위한 설정이며 최적 성능으로 튜닝된 결과는 아닙니다.
RPP는 경로 추종·감속·충돌 검사 방식이므로, 장애물 주변의 우회 경로 생성은 global planner의
재계획에 의존합니다. MPPI는 후보 궤적의 비용을 평가합니다.
([Humble RPP 설명](https://github.com/ros-navigation/navigation2/blob/humble/nav2_regulated_pure_pursuit_controller/README.md),
[Humble MPPI 설명](https://github.com/ros-navigation/navigation2/blob/humble/nav2_mppi_controller/README.md))

정량 비교에서는 지도·시작점·목표점·장애물 배치·공통 파라미터를 고정하고 각 알고리즘의
튜닝값을 함께 기록하세요. **`slam:=true` 모드에서 통합 런치를 재시작하면 Cartographer도 재시작**하므로,
같은 지도로 비교하려면 저장 지도 모드 또는 별도 Cartographer + Nav2 방식을 사용합니다.

## 성능 지표 기록

`record_experiment:=true`를 추가하면 Nav2 목표별로 시계열 CSV, 결과 요약, 파라미터와
선택한 원본 토픽의 rosbag을 저장합니다. 기록기는 주행 명령을 보내지 않습니다.

```bash
ros2 launch tetra_navigation2 tetra_slam_navigation.launch.py slam:=true \
  local_planner:=mppi record_experiment:=true \
  experiment_name:=depth_avoidance scenario:=box03cm_route01

# 실험 종료 후 Excel 비교 보고서
ros2 run tetra_navigation2 experiment_report export \
  --input ~/tetra_experiments/depth_avoidance --xlsx
```

기본 저장 위치는 `~/tetra_experiments/`입니다. 지표 정의, 기록 옵션, 실제 충돌 판정과
공정한 비교 방법은 [실험 기록 가이드](EXPERIMENTS.md)를 참고하세요.

## 깊이 장애물 처리

```text
/camera1/depth/color/points
  → depth_obstacle_filter: base_footprint 기준 주변 바닥 평면 추정
      → /camera1/depth/obstacle_points  → 장애물 표시
      → /camera1/depth/clearing_points  → 관측된 빈 공간 확인
  → local_costmap/depth_voxel_layer + global_costmap/depth_voxel_layer
  → inflation_layer → 경로 계획 / 제어
```

바닥이 약간 굽어 있거나 TF에 작은 높이·각도 오차가 있으면 절대 `z ≥ 0.03 m` 필터만으로
실제 3 cm 물체가 누락될 수 있습니다. `depth_obstacle_filter`는 매 입력에서 RANSAC으로
로봇 앞의 지배적인 바닥 평면을 추정하고 그 면으로부터의 거리를 사용합니다.
카메라 TF를 바닥 측정값에 맞춰 변경하지 않습니다.

| 설정 (`params/navigation.yaml`) | 값 / 의미 |
|---|---|
| `depth_obstacle_filter.min_obstacle_height` | **0.025 m** — 약 3 cm 물체를 포함하기 위한 5 mm 여유 |
| `max_obstacle_height` | 바닥면에서 0.60 m까지 |
| `ground_distance_threshold` | 바닥 평면 적합 허용 오차 0.008 m |
| `max_ground_tilt_deg` | 바닥 평면 기울기 최대 15° |
| `min_ground_inlier_fraction` | 후보 점 중 바닥 지지 비율 최소 30% |
| `max_processing_rate` | 최대 10 Hz, 오래된 입력을 쌓지 않도록 구독 큐 1 |
| `max_clearing_points` | clearing 점군만 최대 32,000점으로 간격 추출; 장애물 표시 점은 유지 |
| 장애물 표시 거리 / 빈 공간 확인 거리 | 카메라에서 각각 2.5 m / 3.0 m |
| `expected_update_rate` | 처리된 관측의 허용 지연 0.5 **초** |

바닥 후보는 `base_footprint` 기준 전방 0.35–2.0 m, 좌우 ±1.0 m, 높이 -0.15–0.10 m에서
가져옵니다. 최대 3,000개 후보로 평면을 추정합니다. 충분한 넓이의 바닥을 찾지 못하면
장애물·clearing 출력을 멈추므로 costmap 관측이 오래된 상태로 판정됩니다.
이 모델은 주변의 지배적인 바닥면을 근사하며, 심한 요철·계단 전체를 복원하는 지형 모델은 아닙니다.
바닥을 가리는 넓은 낮은 평면 물체는 바닥과 혼동될 수 있으므로 실제 실험 물체로 확인해야 합니다.

출력 점군은 **원래 카메라 광학 프레임과 취득 시각**을 유지합니다. 따라서 Nav2는 올바른
카메라 원점에서 3D raytracing을 수행합니다. 바닥 점은 marking에서 제외하면서 clearing에는
남겨, 제거된 장애물 뒤의 바닥·배경을 다시 관측하면 이전 장애물을 지울 수 있게 했습니다.
관측되지 않는 영역을 시간이 지났다는 이유만으로 자동 삭제하지는 않습니다.

두 costmap에 별도 `depth_voxel_layer`를 둡니다. 라이다 레이어의 free-space 관측이 깊이
레이어의 장애물을 직접 지우지 않으며, 각 레이어를 최댓값으로 합친 뒤 기존 inflation을 적용합니다.
높이 voxel 범위는 -0.20–0.80 m입니다. costmap 관측원의 `min_obstacle_height=-0.20`은
기울어진 바닥 위의 낮은 장애물을 버리지 않기 위한 좌표 범위입니다.
**검출할 물체의 높이는 위 전처리 노드의 `min_obstacle_height`에서 조절합니다.**

## RViz와 수신 확인

Nav2 RViz에서 `D435 Obstacles`가 바닥을 제외한 장애물 점군입니다.
`Global Planner → Global Costmap`, `Controller → Local Costmap`으로 실제 비용 반영을 확인합니다.
RGB·깊이 영상도 표시하며, 원본 점군은 `D435 PointCloud`를 켜면 볼 수 있습니다.

```bash
ros2 topic hz /camera1/depth/obstacle_points
ros2 topic hz /camera1/depth/clearing_points
ros2 topic echo /camera1/depth/ground_plane --once
ros2 param get /local_costmap/local_costmap depth_voxel_layer.observation_sources
ros2 param get /global_costmap/global_costmap depth_voxel_layer.observation_sources
```

`ground_plane`의 vector `(a,b,c)`는 `base_footprint` 좌표의 바닥식 `z = a*x + b*y + c`입니다.
약 3 cm 블록을 놓고 두 costmap에 나타나는지, 치운 뒤 바닥을 다시 보았을 때 사라지는지 확인합니다.
단위·합성 입력 검증은 실제 카메라가 모든 재질·거리에서 3 cm 물체를 검출한다는 보장은 아닙니다.

실험의 lidar-only 비교 조건은 두 depth 레이어를 함께 끄면 됩니다.

```bash
ros2 param set /local_costmap/local_costmap depth_voxel_layer.enabled false
ros2 param set /global_costmap/global_costmap depth_voxel_layer.enabled false
# 다시 사용할 때 두 값을 true로 설정
```

## 지도 저장 범위

깊이 장애물은 **실시간 Nav2 costmap**에 반영됩니다. Cartographer의 `/map`과 map_saver가 저장하는
지도는 라이다로 생성한 지도입니다. 깊이 장애물을 저장 지도에 영구 삽입하는 기능은 포함하지 않습니다.
Collision Monitor의 입력은 기존 `/scan`이며, 깊이 장애물 회피는 전역·지역 costmap으로 반영됩니다.

## 빌드와 검증

```bash
cd ~/tetra_ws
colcon build --base-paths src/TETRA_ROS2_M --packages-select tetra_navigation2 --symlink-install --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select tetra_navigation2
```

바닥 평면 적합은 기울기·작은 굴곡·장애물 점이 섞인 경우와, 벽·탁자·불충분한 바닥 입력을 검사합니다.
추가로 별도 ROS 도메인에서 실제 Humble Nav2 플러그인으로 낮은 장애물 표시, 바닥 제외,
라이다의 독립적인 clearing, 깊이 배경 관측에 의한 삭제와 Cartographer 통합 실행을 확인합니다.
컨트롤러 선택 테스트는 공통 설정 보존, 사용자 설정 유지와 잘못된 프로파일 거부를 검사합니다.
합성 센서 입력으로 DWB·RPP·MPPI의 실제 플러그인 로드와 lifecycle 활성화를 확인했으며,
MPPI는 구성요소 통합 실행에서도 확인했습니다. 실제 로봇의 주행 성능 검증과는 구분합니다.

구현 근거: [Humble 관측 버퍼의 좌표 변환·높이 필터](https://api.nav2.org/nav2-humble/html/observation__buffer_8cpp_source.html),
[Nav2 Voxel Layer](https://docs.nav2.org/rolling/configuration_and_development/configuration_guide/core_servers/costmap_2d/costmap_plugins/voxel/),
[SLAM과 Nav2 연결](https://docs.nav2.org/rolling/tutorials/general_tutorials/navigation2_with_slam/navigation2_with_slam/).
실행 파라미터와 플러그인 동작은 설치된 Humble 1.1.20에서 확인합니다.
