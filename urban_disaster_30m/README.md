# 도시 재난 대응 Webots 맵

30 × 30m 도시 블록의 교차로와 골목을 배경으로 다중 로봇의 임무 할당과 재할당을 시연하기 위한 맵입니다. 시작 위치와 충전 위치를 겸하는 구역에 리모 6대가 배치되어 있습니다.

![도시 재난 주행용 지도와 로봇 시작 위치, 재난 지점](docs/map-overview.png)

위 그림은 주행용 점유 지도를 기반으로 제작했습니다. 파란 점은 로봇 시작 위치이며, 주황색 번호는 아래 표의 재난 지점입니다.

## Webots에서 열기

Webots R2025a에서 [worlds/urban_disaster.wbt](worlds/urban_disaster.wbt)를 엽니다. 터미널에서는 이 README가 있는 폴더에서 다음 명령을 실행합니다.

```bash
webots --mode=pause worlds/urban_disaster.wbt
```

맵을 다른 PC로 옮길 때는 모델과 텍스처의 상대 경로가 유지되도록 `urban_disaster_30m` 폴더 전체를 복사합니다.

## 재난 시나리오

| 번호 | 임무 | 투입 대수 | 기준 시간 |
| --- | --- | --- | --- |
| 1 | 화재 진압 | 2–4대 | 30초 |
| 2 | 배전함 복구 | 2–3대 | 20초 |
| 3 | 소화전 수리 | 2–4대 | 20초 |
| 4 | 작은 잔해 제거 | 1–3대 | 10초 |
| 5 | 큰 잔해 제거 | 4–6대 | 50초 |
| 6 | 가로수 제거 | 3–5대 | 30초 |
| 7 | 위험구역 출입 통제 | 1–2대 | 10초 |

[시나리오 설정](scenario.json)에는 재난 좌표, 로봇 시작 위치, 임무별 접근 위치가 정의되어 있습니다. [주행용 정적 지도](maps/disaster_static.yaml)의 해상도는 0.05m/셀입니다.

실제 리모와 가상 리모를 함께 실행하려면 이 도시 월드와 주행용 지도를 하이브리드 실행 설정에 연결하고, 실제 리모의 기준 좌표를 맵의 시작 위치에 맞춰야 합니다.

## 배정 방식 실행

Python 실행 환경에 의존성을 설치합니다. Webots의 Python 명령도 같은 환경의 인터프리터를 사용해야 합니다.

```bash
python3 -m pip install -r requirements-allocation.txt
bash run_allocation.sh milp-cpsat
bash run_allocation.sh cbba
```

`--offline`을 추가하면 창 없이 동일한 격자 배정 실험을 실행합니다. `--unavailable robot6`을 추가하면 4대로 시작하는 조건을 실행합니다. 마지막 `RESULT` 줄에 배정, 거리, 완료 시간, 계산 시간과 논리 메시지 수가 출력됩니다. 세부 조건과 결과는 [배정 방식 비교표](docs/allocation-comparison.md)에 있습니다.

## Webots 재난 대상 YOLO 학습

도시 맵의 Webots 카메라 이미지로 화재, 배전함, 소화전, 작은 잔해, 큰 잔해, 싱크홀을 학습합니다. 촬영용 월드를 임시 생성하고, Webots의 인식 분할 마스크에서 보이는 대상의 경계 상자를 계산합니다. 작은 잔해와 큰 잔해의 클래스는 맵에서 정의한 유형을 기준으로 합니다.

이 폴더에서 Webots가 실행되는 그래픽 세션과 NumPy·Pillow를 사용할 수 있는 Python 환경으로 데이터를 수집합니다. Webots 컨트롤러도 해당 Python 환경을 선택해야 합니다. 학습 환경에는 CPU용 PyTorch와 호환되는 torchvision을 설치한 다음 의존성을 설치합니다.

```bash
python3 -m pip install -r requirements-yolo.txt
python3 run_capture.py
python3 train_disaster.py /path/to/yolo11n.pt --epochs 20
```

촬영 이미지는 `training/dataset/`, 모델은 `training/runs/<실행명>/weights/best.pt`, 시험 지표는 `training/test_metrics.json`에 저장됩니다. 원본 Webots 월드의 물체는 그대로 사용하므로 촬영 각도가 다른 같은 맵에 대한 검증입니다. 실제 카메라와 새 맵은 별도 데이터로 평가해야 합니다.

### 수정된 잔해 2종 모델

작은 잔해와 큰 잔해만 학습하려면 아래 명령을 사용합니다. 모델의 클래스 번호는 작은 잔해 `0`, 큰 잔해 `1`입니다. 데이터셋과 시험 결과는 `training/rubble/`에 생성됩니다.

```bash
DISASTER_CLASSES=rubble DISASTER_CAPTURE_COUNT=110 python3 run_capture.py
DISASTER_CLASSES=rubble python3 train_disaster.py /path/to/yolo11n.pt --epochs 20
```

### 이동 경로에서 잔해 탐지 시험

Webots에서 리모 카메라 높이의 촬영 위치를 주행용 지도상 접근 경로를 따라 이동시킵니다. 학습·검증·시험 세트는 접근 방향을 나눠 수집하며, 시험 세트로 기존 모델과 추가 학습 모델을 비교합니다. 정답 상자와 IoU 0.5 이상 겹치는 올바른 클래스 탐지가 두 샘플 연속 발생하면 해당 접근 경로의 발견으로 집계합니다.

```bash
export DISASTER_CLASSES=rubble DISASTER_CAPTURE_MODE=moving
python3 run_capture.py
base=training/rubble/runs/rubble2/weights/best.pt
python3 train_disaster.py "$base" --epochs 8
python3 evaluate_rubble_routes.py "$base" training/rubble/moving/runs/rubble2/weights/best.pt
```

촬영 데이터와 평가 결과는 `training/rubble/moving/`에 저장됩니다. 접근 경로를 따라 카메라 위치를 갱신하는 시험이며, 탐사 BT의 자율 주행이나 임무 생성은 이 시험에서 실행하지 않습니다.

### 잔해 탐지 결과 합치기

`rubble_fusion.py`에서 두 모델의 같은 종류·위치 탐지를 합칩니다. 두 모델이 동의하면 각 신뢰도 0.30부터, 한 모델만 탐지하면 신뢰도 0.55부터 후보로 사용합니다. 다음 프레임에서 같은 종류와 겹치는 위치를 다시 탐지하면 확정합니다.

```bash
python3 compare_rubble_fusion.py \
  training/rubble/runs/rubble2/weights/best.pt \
  training/rubble/moving/runs/rubble2/weights/best.pt
```

검증 경로에서 기준을 선택하고 별도의 시험 경로에 적용합니다. 결과는 `training/rubble/moving/fusion_results.json`에 저장됩니다. 이 실행기는 녹화 영상으로 탐지 규칙을 검증합니다.

## 찬서 방식 YOLO 연동

작은 잔해, 큰 잔해, 쓰러진 가로수 탐지 모델과 실행 방법은 [도시 재난 데모](../scenarios/disaster_city_demo/README.md#도시-맵-yolo-연동)에 있습니다.
