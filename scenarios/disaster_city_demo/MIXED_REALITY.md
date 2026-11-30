# 실제 LIMO + 가상 9대

## 구성

`disaster_city/profiles/mr20_real_room_ppo7`은 20m 도시 안에 측정한 방을 실제 크기(약 5.15×6.55m)로 배치한다. 실제 robot1은 해당 영역 내 경로를 사용하고, 가상 로봇은 도시 공유 지도를 사용한다. 프로필 좌표는 이 시연 방의 예시이므로 다른 장소에서는 지도와 기준점을 다시 맞춘다.

실제 `/scan`과 저장 지도를 이용한 AMCL 위치 추정 → `map → base_link` TF → 실제 기준점 상대 좌표 → 인증된 TCP JSON(port 17444) → 도시 좌표 변환 → 공통 상태 및 Webots replica 갱신 순서다. 목표는 반대 순서로 변환해 실제 `/navigate_to_pose` Action에 전달한다. 가상 로봇은 `/robotN/navigate_to_pose`를 사용한다.

팀/개별 실행부는 `city_task_manager`의 공통 상태를 공유한다. 실제 robot1 주행은 별도의 `physical_tick` 및 `PhysicalRobot` 연결부가 수행한다. 배정은 임무 시간 2초 주기이며, 실제 로봇 TCP 상태와 TF의 신선도를 별도로 확인한다.

## 실행 준비

1. ROS 2/Nav2, 저장 지도와 AMCL을 실제 LIMO에서 준비한다. 로봇 측 실행 자료는 `hybrid_real/robot_setup/transfer/execution_prepared/`에 있다. 실제 장치의 cmd_vel 출력 토픽과 지도 경로를 맞춘다.
2. 실제 지도 기준점 및 방 영역을 보정하고 로봇 측 `real_reference.json`을 생성한다. 기존 실행의 위치 기준을 다른 방에서 재사용하지 않는다.
3. 양쪽에 동일한 인증키를 로컬 파일로 준비한다. 키와 실제 실행 중 기준점 파일은 저장소에 포함하지 않는다. 로봇 실행기는 `--key-file`, PC는 `CITY_REAL_KEY`로 경로를 지정한다.
4. 실제 위치·방향과 이동 영역을 확인한 후 로봇 측 실행기를 해당 설정으로 시작한다. 구체적인 옵션은 `real_executor.py --help` 및 `hybrid_real/README.md`를 참고한다.

PC 실행 예시:

```bash
export CITY_REAL_IP=192.168.0.131  # 현재 실제 로봇 주소로 변경
export CITY_REAL_KEY=/absolute/path/to/local-pairing.key
export CITY_RL_PYTHON="$PWD/.venv/bin/python"
bash scripts/run_city_mr20_ppo.sh
```

이 명령은 실제 로봇 연결을 사용한다. 모델은 패키지의 `models/ppo_allocation.zip`을 사용한다. 기본 실제 방의 지도와 목표 영역은 프로필에 포함되어 있으나, 현장 초기 위치와 로봇 측 통신/주행 설정은 별도로 준비해야 한다.

## 알려진 한계

- 일반적인 작업 중단·전환과 장기 대기 팀 재배정은 개선 과제다.
- 로봇 간 속도 필터가 있어도 밀집 구간의 교착은 발생할 수 있다.
- 단순 배터리 모델은 실제 배터리 검증을 대체하지 않는다.
- 배포에는 녹화 원본, 통신키, 실행 로그를 포함하지 않는다.
