# tetra_depth_fusion

TETRA DS4-M / ROS 2 Humble의 D435 depth 장애물 인식 및 Nav2 local planner 비교 실험 패키지입니다.

- [패키지 실행 안내](TETRA_ROS2_M/README.md)
- [Nav2 설정과 실행](TETRA_ROS2_M/tetra_navigation2/README.md)
- [실험 기록 및 지표 해석](TETRA_ROS2_M/tetra_navigation2/EXPERIMENTS.md)

수정 소스·모델·지도는 `TETRA_ROS2_M/`에 있습니다. 기본 지도 my_map.yaml, global/local inflation 반경 0.45m.
기반 소스: https://github.com/AIRO-lab/TETRA_ROS2_M (a370398ab6aab8dc20696c5d7b59d026c96f4237) 및 이후 로컬 수정.
각 구성요소의 라이선스는 해당 디렉터리에 보존했습니다.

실험 rosbag/CSV, 빌드 결과, SSH 키는 이번 업로드에 포함하지 않습니다.
원본 작업 경로: `/home/robotdevelop/tetra_ws/src/TETRA_ROS2_M`.
업로드 체크아웃: `/home/robotdevelop/tetra_depth_fusion`.
이 소스는 업로드 시점 스냅샷이며 원본 작업 경로와 자동 동기화되지 않습니다.
