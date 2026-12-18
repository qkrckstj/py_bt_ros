# LIMO + OMX 협동형 자율 소방 로봇

[Webots 다중 로봇 시나리오](../disaster_city_demo/WORK_COURSE.md) · [실기 BT](robot/door_bt/scenarios/limo_room_demo/door_bt/default_bt.xml) · [실기 지도](robot/maps/stops_1213/map.yaml) · [모델 및 Jetson 실행 파일](https://github.com/qkrckstj/py_bt_ros/releases/tag/limo-rescue-20261217)

## 실기 동작 순서

문 앞 이동 → OMX 준비 자세 → 손잡이 파지와 후진 회전 → 우회 주행 → 2번 모형 초 정렬 → 소화포 덮기 → 인형 앞 정렬 → 인형을 적재함에 옮기기 → 출발선 복귀

| 구성 | 실행 방식 |
|---|---|
| [주행](robot/go_saved_pose/) | 문 전용 Nav2와 일반 Nav2를 유지하고 구간별로 전환한다. 실기 지도는 12월 17일 내벽 수정본이다. |
| [문 열기](robot/door_replay/) | 저장한 관절 궤적을 재생하고 차체가 뒤로 회전한다. |
| [소화포](robot/omx_models/OMX_Fire_ACT_090000_LIMO/) | `run_hybrid.py`가 접근·파지·회전·배치를 단계별로 계산한다. |
| [인형 구조](robot/omx_models/FT79_031000/) | BT는 `omx.sh fixed`로 저장한 동작을 실행한다. ACT 추론은 별도 모드다. |
| [카메라](robot/door_bt/rviz_fire/) | RViz는 전방 원본 영상을 표시한다. 초 판별 ONNX와 [손목 파지 인식](robot/omx_grip/)은 독립 실행용이며 기본 BT 목표는 2번 초다. |

## 설치

LIMO 호스트는 ROS 2 Humble과 `~/wego_ws`, OMX는 Jazzy 기반 `open_manipulator`와 `cyclo_intelligence` 컨테이너를 사용한다. `robot/` 아래 폴더는 리모 홈 디렉터리와 대응한다. 기존 파일이 있다면 덮어쓰기 전에 백업한다.

[릴리스](https://github.com/qkrckstj/py_bt_ros/releases/tag/limo-rescue-20261217)의 `omx_fire_home_jetson.tar.gz`는 OMX 컨테이너의 `/workspace/`에 풀어 사용한다. [소스](container/omx_fire_home/)도 함께 제공한다. ACT 추론을 별도로 실행할 때는 각 가중치를 [models.sha256](models.sha256)에 적힌 상대 경로에 `model.safetensors`로 저장한다.

## 실행

모의 실행은 이 폴더에서 `bash robot/door_bt/run_limo.sh --dry-run`으로 시작한다.

실기는 차체와 팔의 경로를 비우고 즉시 정지할 수 있는 모형 환경에서만 사용한다. 일부 구간에서 라이다 장애물 반영이 꺼져 있다. 손목 카메라와 팔로워 단독 제어기, rosbridge를 준비하고 저장된 시작점에서 아래 명령을 순서대로 실행한다.

```bash
bash ~/maps/stops_1213/navdoor/door_boot.sh
bash ~/door_bt/start_nav.sh
```

`NAV_PAIR_READY`가 표시되면 기존 터미널을 유지하고 다른 터미널에서 실행한다. 이 명령은 차체와 팔을 실제로 움직인다.

```bash
bash ~/door_bt/run_limo.sh --live
```
