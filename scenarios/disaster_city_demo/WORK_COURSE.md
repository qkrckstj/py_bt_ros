# 두 리모의 구조 코스 탐색

`dev_chanseo`의 `33642dd`에 포함된 5 cm 해상도 지도와 Webots 월드를 사용한다. 출발 위치는 기존 방의 candle2와 doll 작업 위치다. 방 너머 큰 공간은 두 로봇의 초기 지도에서 미지 셀이다. 시뮬레이션에서 사람 한 명과 불 한 곳을 각각 (-1.35, 3.25) m와 (0.15, 5.45) m에 배치했다. 위치는 `work_course/profile.py`에서 바꿀 수 있다.

## 실행

이 문서가 있는 디렉터리에서 실행한다. Webots, ROS 2 Humble 또는 Jazzy, webots_ros2_driver, Nav2와 Python의 NumPy, SciPy, Pillow, PyYAML이 필요하다. 기본 모드는 두 Webots 리모를 쓴다.

```bash
bash scripts/run_work_course.sh sim
```

실물 연동 모드에서는 robot1이 실제 리모이고 robot2가 Webots 리모다. 실제 리모에서 LiDAR, 위치 추정과 Nav2가 구동 중이어야 한다. PC와 리모는 같은 DDS 도메인에서 통신하고, 실물의 map 좌표가 코스의 map 좌표와 일치해야 한다. 리모의 글로벌 costmap은 미지 구역이 갱신되는 지도(공유 지도는 `/disaster/observed_map`)를 사용해야 한다. 실물이 출발 자세에서 보고하는 위치를 코스의 candle2 (1.9375, 0.9672) m와 대조한다. 시뮬레이션 월드는 실물과 1:1 스케일이다.

```bash
# 실제 리모와 동일한 ROS_DOMAIN_ID를 설정한 셸
bash scripts/run_work_course.sh mixed
```

기본 실물 인터페이스는 스캔 `/scan`, TF `map → base_link`, 액션 `/navigate_to_pose`, lifecycle 노드 `/bt_navigator`다. 네임스페이스를 쓰는 장비는 각각 `COURSE_REAL_SCAN`, `COURSE_REAL_BASE`, `COURSE_REAL_NAV`, `COURSE_REAL_BT`로 변경한다. 실물은 자체 Nav2와 하드웨어 시계를 사용한다. 가상 리모에는 `/robot2/scan`과 `/robot2/navigate_to_pose`를 쓴다.

## 확인할 결과

- RViz의 `/disaster/observed_map`에 두 스캔이 누적된다. 센서가 관측한 자유 셀에서만 탐색 후보를 만든다.
- 팀 BT는 공개된 탐색 후보와 발견된 작업을 기존 `models/ppo_allocation.zip`에 입력한다. 기존 체크포인트는 10대·7종 작업용이므로 빈 로봇 슬롯을 패딩하고, 단일 로봇 작업 슬롯을 구조·탐색 후보에 대응시킨다. 기존 TeamActions가 실행 가능한 로봇과 목표를 짝짓고 PPO의 마스크된 행동 점수로 다음 배정을 고른다. 재학습은 하지 않았다.
- 모의 감지는 0.95 m 이내에서 관측 지도상 시야가 열릴 때 발생한다. 두 로봇 모두 탐색, 구조, 진화가 가능하다. 작업 위치에 정지한 뒤 구조는 4초, 진화는 6초가 걸린다. 이는 시뮬레이션 작업이며 카메라 인식이나 실물 소화기 작동을 포함하지 않는다.
- `/disaster/observation`에서 발견, 작업 진행률, BT 상태를 볼 수 있다. 종료 결과는 `disaster_city/runtime/result.json`, 최종 지도는 `disaster_city/runtime/work_course/observed.yaml`과 `observed.pgm`에 저장된다.

Webots나 로봇 없이 같은 가중치와 BT를 검증하려면 아래 격자 시뮬레이션을 실행한다. 원본 지도는 가상 LiDAR 거리 생성에만 사용한다.

```bash
OPENBLAS_NUM_THREADS=1 python3 -m pytest -q tests/test_work_course.py
```
