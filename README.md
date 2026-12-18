# TurtleBot3 4WD OpenMANIPULATOR

TurtleBot3 Burger의 구동계를 4WD 커스텀 플랫폼으로 확장하고, OpenMANIPULATOR-X와 영상 기반 추종 기능을 결합하여 이동 및 물체 조작을 수행하는 ROS 2 기반 모바일 매니퓰레이터 개발 프로젝트입니다.

## 1. Project Overview

- **목적:** 영상 기반 대상 추종 및 이동·물체 조작 통합 로봇 개발
- **개발 언어:** Python, C/C++
- **주요 기술:** ROS 2 Humble, OpenCV, HSV Color Detection, YOLOv5, TensorFlow Lite, TF2, DYNAMIXEL SDK
- **실행 환경:** ROS 2 Humble, Python 3.10, Raspberry Pi
- **Hardware**
  - TurtleBot3 Burger 4WD Custom Platform
  - OpenMANIPULATOR-X
  - Raspberry Pi 4B (8 GB)
  - LiDAR 및 RGB 카메라
  - DYNAMIXEL 구동 모터

## 2. Key Features

- **4WD Mobile Platform**
  - 기존 좌우 구동 모터에 전륜 모터 2개를 추가한 4륜 차동 구동
  - DYNAMIXEL GroupSyncWrite 기반 4개 모터 속도 명령 전송
  - GroupSyncRead 기반 엔코더 읽기 및 좌우 바퀴별 전·후륜 위치 평균 계산
  - OpenMANIPULATOR-X 통합 펌웨어 및 모터 제어 코드
- **Color & Human Following**
  - OpenCV HSV 마스크 및 색상 영역 기반 대상 추적
  - YOLOv5 계열 TFLite 모델을 활용한 영상 객체 추종
  - 대상의 영상 내 중심 위치와 크기를 이용한 선속도·각속도 제어
  - ROS 2 이미지 구독 및 `/cmd_vel` 속도 명령 발행
- **Coordinate Collection & Manipulation**
  - TF2 기반 로봇 링크 좌표 수집 및 PoseStamped 발행
  - End-effector 카메라 기반 큐브 인식 노드 개발
  - 물체 검출 후 로봇 정지 및 Pick & Place 연계 구조 설계
- **Hardware Diagnostics**
  - DYNAMIXEL ID 검색 및 연결 모터 모델 확인

## 3. Source Code

### ROS 2 Packages

- [`tb3_color_follower`](src/tb3_color_follower): HSV 기반 색상 검출 및 추종 제어
- [`tb3_visual_follower`](src/tb3_visual_follower): YOLOv5/TFLite 기반 영상 추종 노드
- [`tb3_body_follower`](src/tb3_body_follower): 사람 추종 상태 전이 및 속도 제어 개발 코드
- [`tb3_coord_collector`](src/tb3_coord_collector): TF2 기반 링크 위치·자세 수집
- [`tb3_cube_pickplace`](src/tb3_cube_pickplace): 큐브 인식 및 조작 연계 개발 코드
- [`dxl_id_scanner`](src/dxl_id_scanner): DYNAMIXEL 모터 ID 검색 도구

### Firmware

- [`turtlebot3_4way_open_manipulator_firmware`](turtlebot3_4way_open_manipulator_firmware): 4WD 및 OpenMANIPULATOR 통합 펌웨어
- [`turtlebot3_4motor_driver.cpp`](turtlebot3_4way_open_manipulator_firmware/turtlebot3_4motor_driver.cpp): 4개 구동 모터의 속도 명령 및 엔코더 읽기
- [`open_manipulator_driver.cpp`](turtlebot3_4way_open_manipulator_firmware/open_manipulator_driver.cpp): 매니퓰레이터 구동 및 상태 관리
- [`turtlebot3_manipulation`](turtlebot3_manipulation): TurtleBot3 4모터 기반 ROS 2 매니퓰레이터 펌웨어 개발 버전
- [`turtlebot3_ros2_manipulator`](turtlebot3_ros2_manipulator): ROS 2 매니퓰레이터 펌웨어 개발 버전
- [`turtlebot3_with_open_manipulator_core`](turtlebot3_with_open_manipulator_core): 이동 플랫폼 및 매니퓰레이터 통합 제어 개발 버전

### Additional Development Versions

- [`tb3_color_follower`](tb3_color_follower): TFLite 색상 추종 및 클래스 확인 실험 코드
- [`tb3_visual_follower`](tb3_visual_follower): 영상 추종 노드의 추가 개발 버전

## 4. Development Notes

- ROS 2 Humble, OpenCV, NumPy, cv_bridge, TF2, DYNAMIXEL SDK 및 TFLite 실행 환경 필요
- TFLite 모델 파일(`color.tflite`, `body_tracker.tflite`, `cube.tflite`)은 별도로 준비하고 실제 모델 경로에 맞게 설정 필요
- `src/`의 TurtleBot3·매니퓰레이터·LiDAR 관련 일부 외부 저장소는 Git 링크로만 기록되어 있어 의존 소스를 별도로 준비해야 함
- 동일한 ROS 2 패키지 이름의 개발 버전이 중복되어 있으므로 빌드 시 사용할 버전을 구분해야 함
- `tb3_body_follower`의 모델 출력 해석 및 `tb3_cube_pickplace`의 검출 후처리·3D 좌표 변환·MoveIt 연계는 미완성 상태
- 일부 펌웨어의 오도메트리 연계 및 실제 하드웨어 통합 검증 필요
- 모터 드라이버 및 기본 펌웨어는 ROBOTIS TurtleBot3/OpenMANIPULATOR 관련 소스코드를 기반으로 확장됨
