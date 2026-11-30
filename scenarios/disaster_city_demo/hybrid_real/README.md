# 실제 LIMO 1대 + 가상 LIMO 3대

`dev_junyong`의 `784e3c0`에서 실제 연결·영역 분리 코드를 가져와 현재 저장소의 TeamBT/RobotBT 및 비동기 순차 Hungarian 할당에 연결한 별도 하이브리드 진입점이다. 기존 `run_shadow_exploration.sh`와 결과는 그대로 유지한다.

## 배치

설정: `config/environment.json` (좌표 m, 전체 지도 기준)

| 대상 | 설정 |
|---|---|
| 전체 지도 | 기존 24×24m 9개 방 미로, x/y 각각 -12~12 |
| 실제 구역 | 왼쪽 아래 8×8m, x/y 각각 -12~-4; 내부 비움, 두 출입구 폐쇄 |
| 실제 robot1 | (-8,-8), 시작 방향 90° |
| 기지 | (0,-10.5), 기존 기지 |
| 가상 robot2/3/4 | (-0.6,-9.5), (0.6,-9.5), (1.8,-9.5); 모두 90° |
| 통신 | 반경 10m, 기지까지 다중 홉 연결 |

실제 바닥에서는 시작 위치를 8×8m 구역 중앙에 놓고 기준 위치를 취득한다. 실제 좌표의 기준 자세가 시뮬 (-8,-8,90°)에 대응한다. 표시 기지는 통신 모델의 기준점이며 물리 AP 설치 위치를 자동으로 측정하지 않는다. 실제 구역 크기는 로봇 실행기의 ±4m 제한과 맞춰 두었으므로 크기를 바꿀 때 양쪽을 함께 변경해야 한다.

목표뿐 아니라 후보 경로를 구역 내부/외부로 제한한다. 실제 관측은 실제 구역에만, 가상 관측은 바깥에만 병합한다. Nav2 지도도 반대쪽 영역을 점유로 표시한다. 실제 구역을 가상의 관측으로 채우지 않는다. Webots와 RViz에 실제 구역 경계 및 기지를 표시한다.

## 실행하지 않고 검사

저장소 루트에서:

```bash
bash scripts/run_hybrid_real.sh --check
```

파일 및 배치 검사만 하며 ROS 노드, 네트워크 연결, Webots, 실제 주행을 시작하지 않는다.

## 나중에 연결할 때

1. 실제 리모: Humble, 드라이버·LiDAR·SLAM·Nav2. 노트북: Jazzy, Webots R2025a, webots_ros2_driver, Nav2, NumPy, PyYAML, OpenCV.
2. `robot_setup/transfer/execution_prepared`와 `robot_setup/transfer/chanseo_update_download` 안의 파일을 같은 실제 리모 작업 폴더에 배포한다. 실행기는 기존 `~/limo_single_exploration/resource` 설정을 참조한다. 실제 IP와 차체 노드/명령 토픽은 연결 시 확인한다. README의 예전 IP를 확정 주소로 사용하지 않는다.
3. 개인 페어링 키를 양쪽에 준비한다. 키·기준 위치는 저장소에 넣지 않는다. 실제 리모에서 지도 전송 UDP 17442, 명령 수신 TCP 17444를 사용한다. 기준 자세를 취득한 뒤 SLAM을 재시작하면 기준도 다시 취득하고 노트북 연결도 재시작한다.
4. 실제 리모의 매핑/실행기 준비 방법은 함께 가져온 `robot_setup/transfer/*/run_dashboard_*.sh`를 따른다. 실행기는 기본 비활성이고 명시적으로 활성화해야 움직인다.
5. 노트북의 저장소 루트에서 현재 주소/키 경로를 지정하고 수동 실행한다. 이 명령은 연결을 시작하지만 탐사 시작 신호 전에는 이동하지 않는다.

```bash
export HYBRID_ROBOT_IP=<실제_리모_IP>
export HYBRID_KEY_FILE=<개인_페어링키_절대경로>
# 필요한 경우 webots_ros2_driver 등 설치 환경 지정
export HYBRID_ROS_SETUP=<install/local_setup.bash_절대경로>
bash scripts/run_hybrid_real.sh
```

동일한 ROS_DOMAIN_ID=74의 별도 노트북 터미널에서 `/hybrid/mission/start` (std_msgs/msg/Empty)를 보내면 탐사를 시작한다. 중지는 `/hybrid/mission/stop`. 키 인증·기준 자세·지도·Nav2 준비가 맞지 않으면 시작하지 않는다. 물리 실행기에는 자체 스트림 만료/구역/스캔 검사도 남아 있다.

## 적용 범위와 검증 한계

- 현재 로컬 TeamBT/RobotBT와 순차 비동기 Hungarian을 사용한다. 다른 로봇의 임무가 진행 중이어도 준비된 로봇부터 새 목표를 받는다. 입력 좌표 자체가 없으면 팀 연결을 확인할 수 없어 대기한다.
- 구역별 후보 지도와 최신 경로 재검증을 사용한다. 기본 탐색 후보가 없을 때의 중계 이동도 자기 구역을 넘지 않는다. 이미 움직이는 다른 로봇의 임무를 강제로 중단시키는 추가 중계 지원 작업은 이 모드에서 비활성화했다.
- 이 첫 하이브리드 진입점은 실제 연결/공간 분리 검증용이다. 동료의 달 월드를 쓰며, 기존 복잡한 미로의 그림자 회피·6시간 전진 후 복귀 시나리오는 여기로 자동 이식하지 않았다. 기존 시뮬 진입점에는 그대로 남아 있다. 하이브리드에서는 관측률 99%에서 정지하며 자동 복귀하지 않는다.
- 로봇 측 Nav2/스캔 검사는 동료 구현을 유지했다. 공유 지도는 동료의 구역 소유권 병합 방식이며 기존 cooperative pose graph를 사용하지 않는다.
- 오프라인 배치/구역/병합/BT 연결 및 기존 Hungarian 회귀 테스트만 수행했다. 실제 연결·주행, Webots 실행은 사용자 요청에 따라 수행하지 않았다. 실환경 검증 전 주행 성능을 보장하지 않는다.


## 기존 인터페이스 복원 (2026-11-26)

하이브리드 실행도 `rviz/exploration_flat.rviz`와 기존 Pygame BT 렌더러를 사용한다.
공유 지도는 `/map` OccupancyGrid로 표시해 관측된 빈 공간은 흰색, 장애물은 검정으로 보인다.
로봇·목표·통신 범위/연결선은 기존 `/exploration/*` MarkerArray 토픽을 사용한다.
가상 로봇은 기존 FlatDriver와 cooperative FlatMap으로 센싱/매핑한다.
실제 방의 관측은 실제 리모 지도만 사용하며, 가상 관측으로 채우지 않는다.
기존 원본 미로와 순수 시뮬 실행 진입점은 변경하지 않는다. 하이브리드 world 생성에서만 내부 두 벽을 제거하고 두 문을 막는다.
8m 실제 주행 제한 변경은 `real_executor.py`와 `bounded_real_map.py` 두 파일을 실제 리모에 배포하고 해당 프로세스를 재시작해야 적용된다. 노트북의 JSON만 바꿔서는 적용되지 않는다.


## 실제 리모 TF 지연 수정 및 주행 측정 (2026-11-26)

리모 내부 측정에서 odom→base_link 중앙값은 9.6ms, raw scan은 101ms였으나
map→base_link 조회는 중앙값 1.4823초/최대 2.1027초였다.
하이브리드 mapping launch의 minimum_travel_distance=0.0과 minimum_time_interval=0.2가
정지 중에도 SLAM 그래프를 계속 늘리고 있었다. 현재 지도를 serialize한 뒤 같은 지도와
기존 real_reference.json을 유지하며 SLAM만 복원하여 다음 설정을 적용했다:
minimum_travel_distance=0.10m, minimum_time_interval=0.5s, map_update_interval=2.0s.
센서 스캔 시각, TF 안전 만료 기준, 주행 속도 제한은 완화하지 않았다.
설치된 Humble SLAM에는 restamp_tf 파라미터가 선언되지 않아 이를 해결책으로 사용하지 않았다.

수정 후 정지 측정: 조회 지연 중앙값 66.9ms, 최대 262.7ms.
60초 주행 관측: 상태 116개 중 pose_not_ready 0개, pose_age 중앙값 87.2ms,
95백분위 203.2ms, 최대 248.3ms. 실제 위치 순변위 0.914m, 최대 전진 명령 0.16m/s.
이후 LIDAR_OBSTACLE_CLOSE로 정지했으므로 목표 도착이나 전체 탐사 완료를 검증한 것은 아니다.
오래된 위치 정지 문제는 해당 시험에서 재발하지 않았으며 장시간 운전은 별도 검증 대상이다.
시험 결과: output/hybrid_live/tf_latency_before_v2.json, tf_latency_after.json,
tf_latency_motion.json, tf_fix_trial_summary.json. 기존 SLAM 그래프 백업은 리모의
/home/wego/chanseo_hybrid_20261126/before_tf_fix.{data,posegraph}에 보존했다.

근거: https://github.com/SteveMacenski/slam_toolbox/issues/717
(그래프 크기와 스캔 처리 지연에 따른 map→odom TF 지연 사례),
https://github.com/SteveMacenski/slam_toolbox/issues/516
(오도메트리 TF 지연과 스캔 필터 큐의 관계).
