# jetank-nav

JETANK를 미리 스캔한 맵 위에서 자율주행시키고, UE나 웹에서 실시간으로 보는 프로젝트예요. 시뮬레이터와 실제 로봇이 **같은 주행 코드**를 쓰고, 그 아래의 드라이버만 바뀌어요.

```
UE 플러그인 / 웹 뷰어
        │ WebSocket (docs/protocol.md)
      bridge
        │
run.py → runner → navigator → planner, gridmap
                     │ hal.py (Drive, RangeSensor, PoseSource, Clock)
              ┌──────┴──────┐
         jetank/sim     jetank/real ← UDP 위치 ← slam_relay ← ORB-SLAM3 (tools/slam)
```

주행 코드는 표준 라이브러리만 쓰고 Python 3.6에 맞췄어요. 하드웨어 모드에는 `jetbot`, `Jetson.GPIO`, OpenCV가 추가로 필요하고, `align`과 `tools/calibrate_camera.py`에는 numpy와 OpenCV가 필요해요.

## 바로 해보기 (하드웨어 없이)

```
python run.py sim --serve --speed 4
```

브라우저에서 `http://127.0.0.1:8765/`를 열고 지도를 클릭하면 시뮬레이션 로봇이 그 지점으로 가요. 스캔부터 주행까지 전체 흐름은 이렇게 돌려 볼 수 있어요.

```
python run.py sim-scan --out scans/demo
python run.py build-map --log scans/demo/scan.jsonl --out maps/demo_built/map.json --compare maps/demo/map.json
python run.py sim --nav-map maps/demo_built/map.json --random-goals 10 --seed 1
python -m unittest discover -s tests -t .
```

`sim` 결과 그림은 `out/run.png`에 저장돼요. 파란색은 실제 경로, 주황색은 추정 경로, 초록색은 계획 경로, 빨간색은 감지한 장애물, 분홍색은 지도에 없는 실제 장애물이에요.

## 초음파 4방향 스캔과 격자 경로 계획 (화면으로 보기)

```
python run.py scan-live            # 기본 4배속, --speed로 조절
```

브라우저에서 `http://127.0.0.1:8765/`를 열면 스캔이 시작돼요. 전·후·좌·우 초음파 4개의 빔과 격자 지도(흰색 빈 칸, 검은색 장애물, 회색 미확인)가 채워지는 과정이 보여요. 스캔이 끝나면 그 격자만으로 주행하는 모드로 바뀌고, 칸을 클릭하면 A*로 경로를 계산해 이동해요. 센서 장착 각도와 위치는 `config/robot.json`의 `sonars`에 있고, 결과 맵은 `maps/live_built/map.json`에 저장돼요.

## 명령어

| 명령 | 위치 | 하는 일 |
|---|---|---|
| `sim` | PC | 시뮬레이션 주행. `--serve`로 뷰어 연결, `--nav-map`으로 스캔한 맵 사용 |
| `sim-scan` | PC | 시뮬레이터에서 스캔 |
| `scan-live` | PC | 4방향 초음파 스캔을 브라우저로 보고, 끝나면 클릭으로 목적지 지정 |
| `hwcheck` | Jetson | 초음파, 카메라, 위치 수신 점검. `--motors`로 모터까지 |
| `calibrate` | Jetson | 모터 값 측정 |
| `record` | Jetson | 수동 조종하며 영상과 센서 기록 |
| `align` | PC | SLAM 좌표를 실측 지점에 맞춤 |
| `build-map` | PC | 스캔 기록으로 맵 생성 |
| `relay` | Jetson | 실시간 SLAM 위치를 맵 좌표로 변환 |
| `eval-loc` | PC | 위치 추정 합격 여부 판정 |
| `real` | Jetson | 실제 주행. `--goal` 또는 `--serve` |

로봇을 움직이는 명령은 `--confirm-motion` 없이는 실행되지 않아요.

## 문서

- **[docs/runbook.md](docs/runbook.md):** 하드웨어가 도착한 뒤 단계별 절차와 합격 기준
- **[docs/protocol.md](docs/protocol.md):** 뷰어 통신 규약
- **[ue/README.md](ue/README.md):** UE 뷰어 실행법과 플러그인 사용법

## 검증하지 못한 부분

- **ORB-SLAM3 위치 추정:** 시뮬레이터는 카메라 영상을 만들지 않고 실제 위치에 노이즈를 더해 흉내 내요. 마커 없는 방식이 실제 공간에서 통하는지는 `docs/runbook.md` 1단계에서 판정해야 해요.
- **`tools/slam/mono_udp.cc`:** 컴파일한 적이 없어요.
- **`ue/JetankTwin`의 실제 마우스·키보드 입력:** UE 5.7.4에서 빌드하고 시뮬레이터와 연결해 확인했지만, 클릭과 `C` 키는 실제 입력으로 시험하지 못했어요. 클릭과 같은 좌표 계산과 명령 전송은 스크립트로 확인했어요.
- **`jetank/real`:** 가짜 모듈로만 시험했어요. 실제 핀, 라이브러리 버전, GPIO 타이밍은 `hwcheck`로 확인해야 해요.
- **시뮬레이터의 모터와 초음파 모델:** 제가 잡은 추정치예요. 시뮬레이션 수치는 주행 로직의 검증이지 실제 성능의 예측이 아니에요.

## 알려진 한계

전방 초음파 하나로는 옆면을 볼 수 없어서, 지도에 없는 장애물을 측면으로 스칠 수 있어요. 감지 시 좌우로 돌며 폭을 재서 크게 줄였지만 없애지는 못해요. 부딪히면 끼임을 감지해 후진하고 경로를 다시 계산해요. 센서 높이보다 낮은 물체나 천처럼 초음파를 흡수하는 재질도 놓칠 수 있어요. 실제 공간에서 자주 부딪히면 초음파를 서보로 흔들거나 측면 센서를 추가하는 걸 검토해 주세요.
