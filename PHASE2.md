# LIMO 2단계 팀원 설치와 시연

이 브랜치에는 Webots 월드, 지도, YOLO·PPO 모델, ROS 2 노드, 실물 수신기와 실행 스크립트가 들어 있다. `sim3`는 가상 3대, `paired3`는 파란 아바타와 같은 목표를 받는 실물 1대 및 가상 2대를 사용한다. 1단계 실행 결과를 준비하지 않아도 된다.

## 팀원 노트북에 가져오기

처음 받는 경우 아래 명령으로 브랜치 전체를 받는다. 다른 브랜치에 합칠 때에는 작업을 먼저 저장한 뒤 대상 브랜치에서 `git fetch origin`과 `git merge origin/dev_gayeon_work_course_sim3`를 순서대로 실행한다. 최신 커밋 하나만 가져오면 기존 지도와 모델, 2단계 기반 코드가 빠진다. 기존 코드와 합치기 전 별도 폴더에서 먼저 실행해 볼 수 있다.

```bash
git clone --single-branch --branch dev_gayeon_work_course_sim3 https://github.com/qkrckstj/py_bt_ros.git py_bt_ros_phase2
cd py_bt_ros_phase2
```

이후 명령은 모두 **저장소 최상위 폴더**에서 실행한다. 새 터미널도 같은 폴더로 이동한다. 예전에 쓰던 Downloads 폴더나 `.limo-yolo`가 없어도 된다.

## 최초 설치

Ubuntu 22.04 x86_64, 시스템 Python 3.10, ROS 2 Humble Desktop, Webots R2025a가 기준이다. ROS 패키지 저장소와 Webots가 준비된 노트북에서 아래 의존성을 설치한다. Webots가 표준 경로에 없으면 `WEBOTS_HOME`을 설치 폴더로 지정한다.

```bash
sudo apt update
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup ros-humble-webots-ros2-driver \
  ros-humble-rmw-fastrtps-cpp ros-humble-rviz2 ros-humble-tf2-ros ros-humble-tf2 \
  python3-venv python3-pip python3-numpy python3-scipy python3-yaml python3-pil \
  python3-pil.imagetk python3-tk fonts-dejavu-core openssh-client
bash run_yolo_sim.sh setup
```

`setup`은 CPU용 패키지를 다운로드해 `~/.venvs/limo-phase2`에 설치한 뒤 지도 생성, PPO 체크포인트 로딩, YOLO 추론을 검사한다. 매번 다시 설치할 필요는 없다. `bash run_yolo_sim.sh check`로 이 검사만 다시 할 수 있다. 검사 중에는 실물에 연결하지 않는다. 인터넷이 없으면 동일한 패키지의 wheel 파일을 모은 폴더를 `CITY_YOLO_WHEELS`로 지정한다. 이미 ROS와 YOLO를 함께 사용하는 Python이 있으면 설치를 생략하고 `CITY_YOLO_PYTHON`에 해당 실행 파일의 절대 경로를 지정할 수 있다.

`dpkg-query -W ros-humble-tf2 ros-humble-tf2-ros`로 TF 버전을 확인한다. 기존 노트북은 0.25.24 오버레이를 사용했다. 0.25.23에서 스캔 처리 문제가 발생하면 [TF 설정 안내](scenarios/disaster_city_demo/WORK_COURSE.md)를 참고한다. 별도 오버레이가 필요하면 해당 터미널에서 `export CITY_ROS_OVERLAY=/절대경로/setup.bash`로 설정한다.

## 가상 3대 시뮬레이션

터미널 1에서 `bash run_yolo_sim.sh sim3`를 실행하고 Webots와 RViz에 세 리모가 표시되면 준비 완료 로그를 확인한다. 터미널 2에서 `bash run_yolo_sim.sh start`를 실행한다. 종료할 때는 터미널 1에서 Ctrl+C를 누른다.

## 실물 연동

모든 명령은 노트북에서 실행한다. 실물에는 Humble과 WEGO 워크스페이스(`~/wego_ws`), 차체·LiDAR 드라이버와 Nav2, NumPy·SciPy·Pillow·PyYAML이 필요하다. 리모의 현재 IP와 SSH 호스트 키를 확인하고 키 인증을 준비한다. 예시 IP를 실제 주소로 바꾼다. 1단계에서 사용한 차체·LiDAR 및 Nav2를 먼저 종료한다. 실물과 시뮬의 출입구, 수평 벽, 지도 좌표계를 대조한다.

터미널 1에서 수신 파일을 리모의 `~/work_course_pair`에 복사하고 실물 드라이버와 Nav2를 실행한다. 창을 열어 둔다.

```bash
bash scenarios/disaster_city_demo/scripts/run_paired_limo.sh wego@192.168.0.83
```

터미널 2에서 출발 자세를 받고 Webots와 RViz를 연다.

```bash
COURSE_LIMO_HOST=wego@192.168.0.83 bash run_yolo_sim.sh paired3
```

터미널 3에서 준비 완료, 파란 아바타와 실물의 위치·방향, 실제 이동 공간을 확인한 뒤에만 `bash run_yolo_sim.sh paired-start`를 실행한다. **실물이 주행한다.** 중단 요청은 `bash run_yolo_sim.sh paired-stop`이다. 연결이 끊기면 현장에서 실물 정지를 확인한다.

실물은 자체 Nav2와 센서를 사용한다. Webots 버블은 가상 위치를 표시한다. [배치와 양보 규칙, 준비 실패 및 중단 진단](scenarios/disaster_city_demo/WORK_COURSE.md)을 참고한다.
