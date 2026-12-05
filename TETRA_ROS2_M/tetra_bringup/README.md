# TETRA DS4-M bringup — Humble

`tetra_bringup.launch.py`는 모터, SLAMTEC A2M12, RealSense D435 계열 카메라, DS4 모델과 RViz2를 실행합니다.
RViz에는 로봇 모델, 라이다(빨강), 깊이 포인트클라우드(하늘색), RGB·깊이 영상과 카메라 광학축이 표시됩니다.
기본 Fixed Frame은 `odom`입니다.
전원보드는 기본 비활성이며, 포트 등록 후 `enable_interface:=true`로 추가합니다.
모터 드라이버가 `/odom`과 `odom -> base_footprint` TF를 직접 발행합니다. EKF는 실행하지 않습니다.
`params/ekf*.yaml`은 참고용으로 남아 있으며 현재 launch에서 읽지 않습니다.

```bash
ros2 launch tetra_bringup tetra_bringup.launch.py
# RViz 없이 실행
ros2 launch tetra_bringup tetra_bringup.launch.py use_rviz:=false
# 라이다만 실행
ros2 launch tetra_bringup sllidar_a2m12.launch.py
# D435를 사용하지 않을 때
ros2 launch tetra_bringup tetra_bringup.launch.py enable_realsense:=false
# 모터·라이다 없이 D435와 모델만 확인
ros2 launch tetra_bringup tetra_bringup.launch.py enable_base:=false enable_lidar:=false rviz_fixed_frame:=base_footprint
```

| 인자 | 기본값 | 역할 |
|---|---|---|
| `motor_port` | `/dev/tetra/motor` | 모터 제어 보드 |
| `interface_port` | `/dev/tetra/interface` | 전원·입출력 보드 |
| `lidar_port` | `/dev/tetra/lidar` | A2M12 |
| `enable_base`, `enable_lidar` | true | 모터·라이다 실행 여부 |
| `enable_realsense` | true | D435 RGB·깊이·포인트클라우드와 보정된 내부 TF 발행 |
| `enable_interface` | false | 전원·입출력 보드 실행 여부 |
| `use_rviz` | true | bringup과 같은 ROS 환경에서 RViz2 실행 |
| `rviz_config` | 패키지의 `rviz/tetra_bringup.rviz` | RViz 표시 설정 |
| `rviz_fixed_frame` | `odom` | RViz 기준 프레임; 모터 없이 확인할 때 `base_footprint` |
| `use_imu` | false | IAHRS 드라이버 실행만 제어; odom 융합 없음 |
| `enable_service`, `enable_joy`, `enable_web` | false | 제조사 부가 기능 |
| `use_sim_time` | false | 실기 시간 사용 |

라이다는 저장소 안에 클론한 `sllidar_ros2`의 `sllidar_node`를 사용합니다.
A2M12 기본값은 256000 baud, `laser` frame, `Sensitivity`, angle_compensate=true, inverted=false입니다.

카메라는 `camera_name=camera1`, 빈 namespace를 사용하며 다음 토픽을 표시합니다.
RGB와 깊이의 기본 프로파일은 각각 640×480 / 30 fps입니다.

| RViz 표시 | 토픽 |
|---|---|
| D435 RGB | `/camera1/color/image_raw` |
| D435 Depth | `/camera1/depth/image_rect_raw` |
| D435 PointCloud | `/camera1/depth/color/points` |

영상·점군 구독은 Best Effort QoS를 사용합니다. RGB 시야 밖의 유효한 깊이점도 유지하며,
깊이 영상은 원본 깊이 좌표계로 표시합니다(`align_depth.enable=false`).
RViz의 깊이 영상은 화면 표시용으로 밝기를 정규화하며, 원본 토픽은 16UC1(mm)입니다.
현재 드라이버 기본 `clip_distance=2.5` m를 유지합니다.

수신 확인은 별도 터미널에서 할 수 있습니다.

```bash
ros2 topic hz /camera1/color/image_raw
ros2 topic hz /camera1/depth/image_rect_raw
ros2 topic hz /camera1/depth/color/points
ros2 run tf2_ros tf2_echo base_link camera1_depth_optical_frame
```

이미 실행 중인 bringup에는 수정된 launch/RViz 설정이 자동 적용되지 않으므로 재시작합니다.
같은 카메라의 RealSense 드라이버를 중복 실행하지 마세요.
Nav2는 바닥을 분리한 D435 점군을 전역·지역 costmap에 반영합니다.
SLAM과 함께 실행하는 방법은 [Nav2 README](../tetra_navigation2/README.md)를 참고하세요.

의존성 설치, 빌드, USB 별칭 등록과 전체 인자는 [상위 README](../README.md)를 따르세요.
