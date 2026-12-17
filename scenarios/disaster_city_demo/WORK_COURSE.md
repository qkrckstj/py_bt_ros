# 두 리모의 구조 코스 탐색

## 2단계 단독 시연

이 디렉터리에서 먼저 가상 리모 2대로 실행한다. 이 노트북에서는 ROS 2 Humble로 실행한다.

```bash
ROS_DISTRO=humble ROS_DOMAIN_ID=168 bash scripts/run_work_course_phase2.sh sim
```

Webots와 RViz가 뜬 뒤 **2단계 준비 완료** 로그가 나오면, 같은 ROS 환경의 별도 터미널에서 다음 명령을 한 번 호출한다. sim 실행의 기본 ROS 도메인은 168이며, 기본 실행은 로컬 통신만 사용한다.

```bash
source /opt/ros/humble/setup.bash
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/resource/exploration_fastdds.xml"
ROS_DOMAIN_ID=168 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp \
  ros2 service call /disaster/phase2/start std_srvs/srv/Trigger '{}'
```

시작 전에는 두 대 모두 대기한다. 2단계 sim과 paired에서는 두 대가 기존 출구 바로 바깥에서 새 벽 왼쪽 입구를 향해 합류한다. Webots의 하늘색 1번과 자홍색 2번에는 반경 32cm의 버블이 표시된다. 두 대가 앞으로 5초 동안 예정 경유지를 따라 이동할 때 중심 거리가 64cm 미만이 될 것으로 예측되면 둘 다 빨갛게 표시한다. 근접 속도 기반 경고도 같은 색을 쓴다. 버블은 LiDAR와 카메라에서 숨긴다.

1번은 2번의 통과 경로에서 떨어진 관측 가능한 빈 곳으로 비킨다. 양보 후보는 (-0.83, -0.16), (-0.69, -0.15), (-0.91, -0.10) m 순으로 확인한다. 양보가 끝나면 2번이 먼저 통과한다. 2번이 통로 너머로 나가면 1번이 이어서 통과하고 기존 PPO 탐색을 재개한다. 이 순서는 새 통로의 첫 합류에 적용한다. 이후에는 기존 Nav2와 근접 회피를 사용한다. 어느 단계든 75초 안에 끝나지 않으면 시연을 중단한다. `disaster_city/runtime/latest.json`의 `gate`에서 stage, warning, yield_xy, blocker를 확인한다.

### 가상 리모 3대의 출구 통과 후 양보

`bash scripts/run_work_course_phase2.sh sim3`로 실행하고 위의 시작 서비스를 호출한다. 세 대가 출구를 통과한 뒤에는 각 리모의 Nav2 계획 경로를 앞쪽 3m까지 비교한다. 서로 보이는 두 대의 경로가 관측된 빈 공간에서 교차하면 두 경로를 저장하고 Nav2의 `FollowPath`로 그대로 따라간다. RViz의 `/robotN/course_path`는 이때 저장된 경로를 표시한다.

두 리모의 중심 간 거리가 76cm 이내로 좁혀져 버블이 빨개지고 안전하게 비킬 공간이 있을 때만 한 대가 비킨다. 같은 방향으로 이동하거나 교차하지 않고 스쳐 지나가는 경우에는 양보 목표를 보내지 않는다. 양보 우선순위는 노랑, 파랑, 핑크다. 상대가 교차점을 지나고 안전거리가 확보되면 원래 경로의 남은 부분에 다시 합류한다. 작업 중인 리모가 길을 막거나 복귀 경로가 위험하거나 경로 추종에 실패하면 기존 목표까지 Nav2로 다시 계획한다.

Webots 왼쪽 위에 양보하는 리모는 `MOVING ASIDE`, 통과하는 리모는 `PASSING`으로 표시된다. 버블 반경은 36cm이고 테두리 사이가 4cm 이내일 때만 빨갛게 변한다. 간격이 벌어지면 양보 동작을 마치는 중에도 원래 색으로 돌아간다. `disaster_city/runtime/events.jsonl`에서 `route_lock`으로 경로 저장, `peer_yield`로 양보, `route_rejoin`으로 경로 복귀를 확인한다. `peer_resume`은 양보 종료 이유를, `route_release`는 경로 고정 해제 이유를 기록한다. 로그의 로봇 번호는 0부터 시작한다. `paired3`도 Webots에서 같은 교차 판단을 사용한다.

### 교실 설치와 출발 위치

- 사진을 기준으로 잡은 가정값이다. 지도 좌표계는 m 단위이며 오른쪽이 +x, 위쪽이 +y다. 실측과 다르면 `disaster_city/work_course/gate.py`의 벽과 출발점, `merge.py`의 통과 경유지를 함께 검토하고 실물 준비부터 다시 실행한다.
- 기존 곡선 벽에서 왼쪽으로 수평 벽을 설치한다. 중심선은 (-1.21, 1.15)에서 (0.53, 1.15)까지다. Webots 길이 1.74m, 두께 20cm, 높이 32cm다. 수평 벽이 기존 벽에 닿게 하고 왼쪽에 통로를 남긴다. 실제로 열려 있는 폭과 양보 위치의 여유를 확인한다.
- 1번의 sim 기준 위치는 (0.50, 0.04), 2번은 (0.02, 0.69)다. 둘 다 왼쪽(−x)을 향한다. paired에서는 기존 문을 갓 지난 위치에 놓은 실물의 현재 자세를 읽어 1번에 적용한다. 실제 출발점과 로봇 방향이 화면에 일치하는지 확인한다.
- 새 벽은 Webots 월드와 실물 WEGO 지도 사본에 반영한다. 원본 지도는 보존한다. 공유 관측 지도에는 기존 방과 두 차체 바로 아래의 검증한 공간만 미리 채우며, 외부 벽은 스캔으로 드러난다.

## 2단계 paired3 실행

실물 1대와 그 아바타인 파란 리모, 가상 리모 2대가 참여한다. Webots의 세 대가 `sim3`와 같은 출입구 정렬, 경로 추종, 버블 경고, 탐색 및 작업 배정을 사용한다. 출발 자세는 실물에서 가져온다. 가상 두 대는 원래 출발 위치에서 최대 80cm 범위에서 벽과 겹치지 않고 리모 간 중심 거리가 78cm 이상인 지점을 찾는다. 준비 뒤 실물의 위치가 15cm 또는 방향이 25°를 넘게 바뀌면 다시 준비한다.

아래 paired 절차의 **터미널 1을 먼저 실행**해 실물 수신기를 갱신한다. 터미널 2에서만 다음 명령으로 바꾼다. 시작과 정지는 아래 터미널 3과 같다.

```bash
COURSE_LIMO_HOST=wego@192.168.0.83 bash scripts/run_work_course_phase2.sh paired3
```

노트북의 YOLO 실행 스크립트를 쓸 때는 [저장소 최상위 폴더](../../PHASE2.md)에서 터미널 2에 `COURSE_LIMO_HOST=wego@192.168.0.83 bash run_yolo_sim.sh paired3`를 입력한다. 터미널 3의 시작은 `bash run_yolo_sim.sh paired-start`, 정지는 `bash run_yolo_sim.sh paired-stop`이다. 주소는 현재 리모 IP로 바꾼다.

출입구에서 파란 리모의 양보 경유지는 실물에도 전달된다. 출구를 통과한 뒤에는 탐색 목표를 벽 위쪽으로 한정한다. 교차 구간에서 파란 아바타가 경로 추종 방식을 바꿔도 실물의 진행 중인 목표는 유지하고 가상 상대가 비킨다. 버블은 Webots 좌표를 기준으로 한다. 실물은 자체 지도와 센서로 경로를 계산하므로 경로와 도착 시간이 다를 수 있다. 실물 지도 사본에는 수평 벽만 추가하며 Webots 중앙 칸막이는 추가하지 않는다.

상태 조회 응답이 누락되면 실물 수신기가 다시 조회한다. 활성 확인 유효 시간은 3초이며 재요청 자체로 연장되지 않는다. `events.jsonl`의 `pair_stopped`에 중단 시점 명령 번호, 목표와 사유가 남는다.

## 2단계 paired 실행

Webots 리모 두 대가 가상 LiDAR로 지도를 만들고 기존 시뮬레이션의 탐지와 작업 배정을 수행한다. 가상 리모1과 실물 리모는 같은 map 목표 좌표와 방향을 받아 각자의 Nav2로 이동한다. 실물은 WEGO에 등록된 지도와 로컬 센서를 사용한다. 두 환경의 지도 원점, 축과 단위가 일치해야 한다. 경로와 도착 시각은 다를 수 있다. 버블은 두 가상 로봇의 위치를 기준으로 그린다. 실물 위치는 준비할 때 읽고 주행 중에는 실물의 목표별 도착 응답을 확인한다.

아래 터미널은 모두 노트북에서 이 문서가 있는 디렉터리를 기준으로 연다. 예시 IP는 리모의 현재 주소로 바꾼다. 노트북에서 리모에 SSH 키로 로그인할 수 있어야 하며 호스트 키도 등록돼 있어야 한다. 리모의 기존 LiDAR·Nav2 실행은 먼저 종료한다.

**터미널 1에서 실물 준비**

```bash
bash scripts/run_paired_limo.sh wego@192.168.0.83
```

스크립트는 수신 코드와 문 앞 정합용 지도 파일을 리모의 `~/work_course_pair`에 복사한다. 리모에는 Humble과 WEGO 워크스페이스, Python의 NumPy, SciPy, Pillow, PyYAML이 필요하다. LiDAR, 차체, EKF, AMCL과 Nav2를 도메인 0의 로컬 통신으로 실행한다. `drive:=true`로 차체에 연결되며 주행 목표는 별도 시작 요청 후 전달된다. 이 터미널은 유지한다.

**터미널 2에서 출발 위치를 읽고 Webots와 RViz 실행**

```bash
COURSE_LIMO_HOST=wego@192.168.0.83 CITY_YOLO=0 bash scripts/run_work_course_phase2.sh paired
```

위 예시는 YOLO 없이 연결과 주행을 확인한다. YOLO 실행 환경이 있으면 `CITY_YOLO=0`을 빼면 된다. Humble의 TF 수정 오버레이가 다른 폴더에 있으면 이 명령 전에 `CITY_ROS_OVERLAY`에 해당 setup.bash 경로를 내보낸다.

새 벽을 설치하고 리모를 기존 출구를 갓 지난 지점에 정지시킨 상태에서 실행한다. 리모가 자체적으로 현재 위치를 읽는다. 초기 TF가 없으면 리모 안에서 문 앞 스캔 정합으로 AMCL을 초기화한다. 출발 자세만 한 번 노트북으로 보내고 실물 TF, 영상, 지도, 스캔은 전송하지 않는다. 실물 Nav2가 첫 경유지까지 경로를 확인한다. 준비 후 리모를 옮긴 경우 터미널 2를 종료하고 다시 실행해 출발 자세를 새로 읽는다.

**터미널 3에서 시작과 정지**

두 창에서 출발 자세를 확인하고 터미널 2에 **2단계 준비 완료**가 표시되면 아래 시작 명령을 실행한다. 이 명령은 실물도 움직인다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=168 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTRTPS_DEFAULT_PROFILES_FILE="$PWD/resource/exploration_fastdds.xml"
ros2 service call /disaster/phase2/start std_srvs/srv/Trigger '{}'
```

주행을 중단하려면 같은 터미널에서 다음 명령을 실행한다.

```bash
ros2 service call /disaster/phase2/stop std_srvs/srv/Trigger '{}'
```

paired는 실물 Nav2에서 첫 접근점과 이후 각 합류 경유지까지의 경로를 확인한다. 목표에 도달하지 못하는 경로는 거절한다. 합류 중에는 방향 오차 35°를 허용한다. 실물 제어기가 DWB이면 전진을 끝내고 회전하는 거리와 도착 판정 반경을 12cm로 맞춘다. 터미널 1의 `paired DWB` 로그로 변경 전후 값을 확인한다. 터미널 2에는 실물 목표까지의 직선거리와 목표 방향 오차가 약 2초마다 표시된다.

가상 리모1과 실물 리모의 현재 명령이 모두 완료돼야 다음 경유지로 넘어가거나 작업 시간이 누적된다. 실물은 Nav2 성공과 목표까지 14cm 이내의 위치를 모두 확인한다. 연결 후 2초간 응답이 없거나 주행 중 실물 센서·위치가 끊기거나 목표가 실패하면 진행을 중단하고 활성 목표 취소를 요청한다. 자동 재출발은 없다. 정지 요청 응답과 실물 취소 확인은 별개다. 연결이 끊기면 실물의 실제 정지 여부를 현장에서 확인한다.

`/disaster/observation` 또는 `disaster_city/runtime/latest.json`의 `readiness.start_blocker`에 준비 대기 사유가 기록된다. `readiness.paired`에는 명령 번호, 상태, 양쪽 도착 대기 여부, 중단 사유가 나온다. `stopped`는 실물 측에서 진행 중인 목표가 없음을 확인한 상태다. `closed`는 통신이 종료되어 확인할 수 없는 상태다. 재시작할 때는 터미널 2부터 다시 실행한다.

## 2단계 mixed 실물 연결과 준비

실물 리모를 출구 안쪽에 정지시키고 아래의 실물 ROS 환경을 켠다. 노트북에서 실행하는 이 명령 자체가 첫 준비 요청이다. 실물의 최신 `map → base_link`를 받아 Webots의 복제본과 RViz의 출발 자세로 사용한다. TF를 받을 수 없으면 준비 실패 사유를 출력한다.

```bash
ROS_DISTRO=humble ROS_DOMAIN_ID=0 bash scripts/run_work_course_phase2.sh mixed
```

창이 열린 뒤에는 실물 Nav2가 저장한 자세에서 첫 출구 경유지까지 경로를 계산한다. 현재 상태는 `/disaster/observation`의 `readiness.prepared_pose`, `readiness.exit_path_ready`, `readiness.start_blocker`에서 확인한다. 리모를 옮겼거나 경로를 다시 확인할 때만 다음 준비 서비스를 호출한다.

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 service call /disaster/phase2/prepare std_srvs/srv/Trigger '{}'
```

**2단계 준비 완료** 로그가 나오면 같은 노트북 터미널에서 별도로 주행을 시작한다. mixed는 기존 문 안쪽 출발과 1번 선통과 순서를 유지한다.

```bash
ros2 service call /disaster/phase2/start std_srvs/srv/Trigger '{}'
```

## 기존 코스 실행

두 리모는 문 바로 밖에서 북쪽(+y)을 향해 출발한다. robot1은 문 가까운 (0.08, 0.46) m, robot2는 (-0.60, 0.70) m에 배치한다. 실물 연동 모드에서 robot1이 실제 리모다. 두 리모는 출구 경유지 없이 바깥 수색을 시작한다.

Webots에서는 가운데 두 교통콘을 두께 0.15 m의 벽으로 연결한다. 문 밖에서 출발하는 기존 코스는 이 벽과 두 시작점 주변 반경 0.32 m를 초기 지도에 포함한다. 문 안에서 출발하는 mixed에서는 중앙벽과 두 시작점 주변을 미지 상태로 두고 LiDAR가 관측한 부분부터 공유 지도에 표시한다.

## 실행

이 문서가 있는 디렉터리에서 실행한다. Webots, ROS 2 Humble 또는 Jazzy, webots_ros2_driver, Nav2와 Python의 NumPy, SciPy, Pillow, PyYAML이 필요하다. 기본 모드는 두 Webots 리모를 쓴다.

```bash
bash scripts/run_work_course.sh sim
```

실행 스크립트는 이 저장소의 `simulation/webots_ros2_limo`와 시나리오를 Python 경로에 추가하므로, ZIP을 다른 경로에 풀어도 별도 Python 패키지 설치 없이 소스 모듈을 찾는다. ROS 드라이버와 Nav2는 Ubuntu에 설치되어 있어야 한다.

Ubuntu 22.04 / ROS 2 Humble에서 `ros-humble-tf2-ros` 0.25.23은 LaserScan 처리 중 TF 버퍼가 교착되는 알려진 결함이 있다. 이때 위치 발행은 계속되지만 Nav2는 같은 시각의 TF 오류를 반복하며, 종료 시 SIGKILL이 필요할 수 있다. [ROS 공식 변경 기록](https://github.com/ros2/geometry2/blob/humble/tf2_ros/CHANGELOG.rst)에 수정된 0.25.24가 명시되어 있다. `dpkg-query -W ros-humble-tf2 ros-humble-tf2-ros`로 시스템 버전을 확인한다.

현재 PC에는 공식 ROS 저장소에서 받은 tf2/tf2_ros 0.25.24를 `disaster_city/runtime/native_tf2`에 별도로 풀어 두었다. 시스템 패키지는 변경하지 않았다. 위 `sim` 명령은 이 디렉터리의 `setup.bash`가 있으면 자동으로 사용한다. 다른 PC로 소스만 옮기는 경우 이 로컬 런타임도 보존하거나, 시스템의 tf2/tf2_ros를 수정 버전으로 준비해야 한다. `CITY_ROS_OVERLAY`를 명시하면 그 설정을 우선한다.

실물 연동 모드에서는 robot1이 실제 리모이고 robot2가 Webots 리모다. 실제 리모에서 LiDAR, 위치 추정과 Nav2가 구동 중이어야 한다. PC와 리모는 같은 DDS 도메인에서 통신하고, 실물의 map 좌표가 코스의 map 좌표와 일치해야 한다. 리모의 글로벌 costmap은 미지 구역이 갱신되는 지도(공유 지도는 `/disaster/observed_map`)를 사용해야 한다. 실물이 출발 자세에서 보고하는 위치를 코스의 문 밖 (0.08, 0.46) m, yaw +90°와 대조한다. 시뮬레이션 월드는 실물과 1:1 스케일이다.

```bash
# 실제 리모와 동일한 ROS_DOMAIN_ID를 설정한 셸
bash scripts/run_work_course.sh mixed
```

기본 실물 인터페이스는 스캔 `/scan`, TF `map → base_link`, 액션 `/navigate_to_pose`, lifecycle 노드 `/bt_navigator`다. 네임스페이스를 쓰는 장비는 각각 `COURSE_REAL_SCAN`, `COURSE_REAL_BASE`, `COURSE_REAL_NAV`, `COURSE_REAL_BT`로 변경한다. 실물은 자체 Nav2와 하드웨어 시계를 사용한다. 가상 리모에는 `/robot2/scan`과 `/robot2/navigate_to_pose`를 쓴다.

WEGO 리모에서 LiDAR를 미리 켜고, 복사해 둔 `real_work_course.launch.py`를 실행하면 리모에 설치된 코스 지도, AMCL, 오도메트리와 Nav2를 올릴 수 있다.

```bash
source /opt/ros/humble/setup.bash
source ~/wego_ws/install/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 launch ~/real_work_course.launch.py drive:=false
```

`drive:=false`는 바퀴 드라이버를 Nav2 속도 출력에서 분리한다. 실물 Nav2의 글로벌 costmap은 `/robot1/course_navigation_map`을 사용한다. 실물 위치 추정이 아직 초기화되지 않았으면 mixed 준비 단계에서만 스캔 정합으로 AMCL 초기화를 시도하고, 이후 라이브 TF를 기다린다. 실물 주행 시에는 리모 런처를 `drive:=true`로 실행한다.

Webots와 RViz에서 하늘색은 리모 1, 자홍색은 리모 2다. sim에서는 하늘색의 `SIM (hardware start)`가 실물 로봇이 출발할 자리를 뜻한다. mixed에서는 리모 1이 실제 리모의 위치를 따라간다. 실행한 터미널에는 각 리모의 실제·가상 구분과 작업 상태가 바뀔 때마다 표시된다.

## 가상 리모의 YOLO 인식

`run_work_course.sh`와 `run_work_course_phase2.sh`는 기본으로 코스 전용 `disaster_city/models/work_course_yolo.pt`를 실행한다. 이 모델은 이 코스의 파란 구조 대상과 주황색 화재 표식을 Webots에서 촬영해 학습했다. 영상 입력은 각 가상 로봇의 `/robotN/disaster_rgb`이고, 카메라 창에는 클래스와 신뢰도가 표시된다. `/disaster/yolo_confirmed`에서 연속 프레임 검출을, `disaster_city/runtime/events.jsonl`에서 실제 작업 등록(`discovered`, `source=yolo`)을 확인할 수 있다. 거리와 시야는 검출된 표식을 기존 작업 좌표에 연결할 때 사용한다.

학습에는 같은 지도에서 시점과 거리를 바꿔 촬영한 640장, 체크포인트 선택에는 별도 120장을 썼다. 학습·선택에서 제외한 160장에서 배포 설정(입력 224 px, 신뢰도 0.5, 평가 IoU 0.5)으로 측정한 단일 프레임 정밀도/재현율은 사람 98.0%/83.3%, 화재 97.5%/87.5%였다. 이 수치는 해당 가상 표식에 대한 결과다.

YOLO에는 ROS 2의 `rclpy`, OpenCV, PyTorch, Ultralytics를 불러올 수 있는 Python이 필요하다. 실행 스크립트가 가상환경을 찾으며, 다른 환경은 `CITY_YOLO_PYTHON=/경로/bin/python`으로 지정한다. 이전 LiDAR·거리 기반 발견 방식은 `CITY_YOLO=0 bash scripts/run_work_course.sh sim`으로 실행한다.

## 확인할 결과

- 시뮬레이션에서 각 리모의 Nav2는 전용 지도(/robot1/course_navigation_map, /robot2/course_navigation_map)를 받는다. 이 지도는 상대의 현재 위치 주변 0.53 m를 임시 장애물로 포함한다. 공유 관측 지도에는 이 영역을 저장하지 않는다. 사람을 발견하면 탐색 중인 로봇도 즉시 구조 배정 후보가 된다.
- RViz의 `/disaster/observed_map`에 두 스캔이 누적된다. 상대 리모의 최근 위치를 알면 중심에서 0.25 m 이내에 있는 반사점은 고정 장애물로 기록하지 않는다. 그 뒤의 가려진 공간을 자유 셀로 처리하지 않으며, Nav2의 실시간 스캔과 충돌 회피는 그대로 유지한다. 센서가 관측한 자유 셀에서만 탐색 후보를 만든다. 한 대가 이미 이동하거나 작업 중이면 다른 한 대의 탐색 후보에서 상대에게 더 가까운 지점과 상대의 현재 위치 및 목표 주변 0.8 m를 제외한다.
- 선두는 중앙 벽을 기준으로 왼쪽, 후속은 오른쪽 탐색 목표를 먼저 받는다. 맡은 쪽에 후보가 없고 상대가 탐색 중이 아니면 다른 쪽도 살필 수 있다.
- 탐색은 도달할 수 있는 바닥 중 도착 방향의 약 1 m 안에 새로 관측할 미지 구역이 보이는 후보를 먼저 배정한다. 이 후보는 1.8 m보다 멀거나 현재 진행 방향 밖에 있어도 선택할 수 있다. 벽으로 가려진 미지 구역은 후보 점수에 반영하지 않는다. 이런 후보가 없으면 이미 매핑됐어도 근거리 확인이 끝나지 않은 바닥을 수색한다. 이때 좌우 50도 안쪽, 거리 0.7~1.8 m, 벽이나 미지 셀과 0.32 m 이상 떨어진 후보를 우선한다.
- 팀 BT는 공개된 탐색 후보와 발견된 작업을 기존 `models/ppo_allocation.zip`에 입력한다. 기존 체크포인트는 10대·7종 작업용이므로 빈 로봇 슬롯을 패딩하고, 단일 로봇 작업 슬롯을 구조·탐색 후보에 대응시킨다. 기존 TeamActions가 실행 가능한 로봇과 목표를 짝짓고 PPO의 마스크된 행동 점수로 다음 배정을 고른다. 재학습은 하지 않았다.
- sim에서는 왼쪽 벽 근처 사람 (-1.75, 3.50) m와 위쪽 사람 (-0.30, 5.15) m를 배치한다. 구조에 각각 8초가 걸리며 완료 후 사람 표시는 사라진다.
- sim에서 근거리 화재 (-0.27, 1.50) m는 한 대가 10초 동안 진화한다. 오른쪽 위 화재 (0.82, 4.30) m는 한 대가 시작하며 총 30초의 유효 진화 시간이 필요하다. 진화 진행 24~26초 사이에서 실행마다 한 번 무작위로 화재가 확대된다. 확대하면 두 번째 작업 위치가 열리고 기존 진화량을 보존한 채 진행을 멈춘다. 두 대가 서로 다른 작업 위치에 도착해 정지한 뒤 남은 진화를 이어간다. Webots에는 커진 불과 지원 요청이 표시되고 RViz에는 도착 인원과 필요 인원이 표시된다.
- 가상 리모는 RGB 카메라로 사람과 화재를 발견한다. 각 카메라에서 같은 클래스의 상자가 두 프레임 연속 확인되면, 촬영 시점의 로봇 자세와 상자의 방향을 이용해 관측 지도에서 보이는 같은 종류의 작업 좌표와 연결한다. 출구를 통과한 로봇만 작업을 등록한다. 실물 연동 모드에서는 가상 리모 2가 YOLO를 쓰고, 실물 리모 1은 0.95 m 거리와 관측 지도 시야로 발견한다. 네 작업을 모두 마치면 종료한다.
- `/disaster/observation`에서 발견, 작업 진행률, BT 상태를 볼 수 있다. 종료 결과는 `disaster_city/runtime/result.json`, 최종 지도는 `disaster_city/runtime/work_course/observed.yaml`과 `observed.pgm`에 저장된다.

Webots나 로봇 없이 같은 가중치와 BT를 검증하려면 아래 격자 시뮬레이션을 실행한다. 원본 지도는 가상 LiDAR 거리 생성에만 사용한다. 두 배치 모두 ROS나 하드웨어 연결 없이 검사한다.

```bash
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 PYTHONPATH="$PWD/../../simulation/webots_ros2_limo:$PWD/../..:$PWD:${PYTHONPATH:-}" OPENBLAS_NUM_THREADS=1 python3 -m pytest -q tests/test_work_course.py
```
