# 하드웨어 도착 후 실행 절차

순서대로 진행하면 돼요. 각 단계의 합격 기준을 통과한 뒤 다음 단계로 넘어가세요. 수치 기준은 초기 목표라서 현장에 맞게 조정해도 괜찮아요.

`python3` 명령은 Jetson에서, `python` 명령은 PC에서 실행해요.

## 0단계: 하드웨어와 캘리브레이션

1. **복사와 테스트:** 폴더를 Jetson에 복사하고 `python3 -m unittest discover -s tests -t .`를 실행해요. numpy, OpenCV, Pillow가 없으면 해당 테스트는 건너뛰어요.
2. **배선:** HC-SR04의 Echo는 5V라서 **레벨 시프터나 분압 저항을 거쳐** 연결해요. 직결하면 Jetson이 손상될 수 있어요. JETANK 확장 보드가 쓰지 않는 핀인지도 확인해 주세요.
3. **핀 설정:** `config/robot.json`의 `ultrasonic_trig_board_pin`, `ultrasonic_echo_board_pin`에 BOARD 핀 번호를 적어요.
4. **센서 점검:** `python3 run.py hwcheck`를 실행해요. `pose` 항목은 SLAM을 켜기 전까지 FAIL이 정상이에요.
5. **모터 점검:** 로봇을 **바닥에서 띄운 뒤** `python3 run.py hwcheck --motors`를 실행해요. 방향이 반대면 `motor_left_sign`이나 `motor_right_sign`을 `-1`로 바꿔요. `jetbot` 라이브러리의 호출 방식이 달라 실패하면 `jetank/real/backend.py`의 `JetbotDrive`만 고치면 돼요.
6. **모터 캘리브레이션:** 1m 이상 빈 바닥에서 `python3 run.py calibrate --confirm-motion`을 실행해요. 안내에 따라 줄자로 잰 값을 입력하고, 출력된 값을 `calibration`에 넣어요.
7. **치수 측정:** 아래 값을 실측해서 넣어요.
   - `nav.sensor_offset_m`: 회전 중심에서 초음파 센서 앞면까지의 거리
   - `nav.robot_radius_m`: 회전 중심에서 차체 가장 먼 지점까지의 거리
   - `hardware.camera_forward_offset_m`: 회전 중심에서 카메라까지의 앞쪽 거리
8. **빔 폭 측정:** 벽 없는 곳에서 막대를 센서 앞 1m 거리에 두고 좌우로 옮기며, 반응이 사라지는 각도를 재요. 그 절반을 `mapping.beam_half_deg`에 넣어요. 임시값 7.5°는 시뮬레이션 기준이고, 실제로는 15° 안팎일 수 있어요.
9. **카메라 고정과 보정:** 팔 자세를 고정하고 이후에는 바꾸지 마세요. 체커보드 사진을 여러 각도로 15장 이상 찍어서 PC에서 아래 명령을 실행해요. `--cols`, `--rows`는 안쪽 코너 수예요.

   ```
   python tools/calibrate_camera.py --images "calib/*.jpg" --cols 9 --rows 6 --square 0.025 --out tools/slam/jetank_mono.yaml
   ```

**합격 기준:** 20cm~2m 거리 오차 ±3cm 이내, 재투영 오차 1px 미만, 30cm 이내 물체에 수동 전진이 거부될 것.

## 1단계: 위치 추정 검증 (진행 여부를 결정해요)

**ORB-SLAM3 빌드.** 먼저 PC(Ubuntu 또는 WSL2)에서 빌드해요. 그다음 `tools/slam/mono_udp.cc`를 `ORB_SLAM3/Examples/Monocular/`에 복사하고 `CMakeLists.txt`에 아래를 추가해요. 이 파일은 아직 컴파일해 본 적이 없어서 첫 빌드 때 작은 수정이 필요할 수 있어요.

```cmake
add_executable(mono_udp Examples/Monocular/mono_udp.cc)
target_link_libraries(mono_udp ${PROJECT_NAME})
```

**측정 지점 준비.** 바닥에 줄자로 잰 지점을 4곳 이상, 일직선이 되지 않게 정하고 좌표를 `points.json`에 적어요. 이름은 로봇에서 `m` 키를 누른 순서대로 `M1`, `M2`, ...로 매겨져요. `yaw_deg`는 평가에 쓸 때만 넣으면 돼요.

```json
{"M1": {"x": 0.5, "y": 0.5}, "M2": {"x": 4.0, "y": 0.5}, "M3": {"x": 4.0, "y": 4.0}, "M4": {"x": 0.5, "y": 4.0}}
```

**순서.**

1. **기록(Jetson):** `python3 run.py record --out scans/room --confirm-motion`을 실행하고 공간을 2~3바퀴 천천히 돌아요. 각 측정 지점에서 멈춰 `m`을 눌러요.
2. **맵 생성(PC):** `settings`에 `System.SaveAtlasToFile`을 켜고 실행해요.

   ```
   ./mono_udp map ORBvoc.txt jetank_mono.yaml scans/room/video.avi scans/room/frames.csv scans/room/trajectory.txt
   ```

3. **좌표 정렬(PC):** 출력된 rms가 10cm보다 크면 측정 지점이나 SLAM 결과를 다시 확인해요.

   ```
   python run.py align --log scans/room/scan.jsonl --trajectory scans/room/trajectory.txt --points points.json --out slam_to_map.json
   ```

4. **실시간 위치 추정(Jetson):** 시간을 두고 다른 조명에서 아래 세 프로세스를 띄워요. `settings`에는 `System.LoadAtlasFromFile`을 켜요.

   ```
   python3 run.py relay --transform slam_to_map.json
   ./mono_udp localize ORBvoc.txt jetank_mono.yaml "<config의 camera_gstreamer 값>" 5598
   python3 run.py record --out scans/eval --no-camera --confirm-motion
   ```

   같은 지점들을 다시 돌며 `m`을 눌러요. 이번에도 이름은 `M1`부터 매겨지니 같은 순서로 도세요.
5. **판정(PC):** `python run.py eval-loc --log scans/eval/scan.jsonl --points points.json`

**합격 기준:** 위치 추정 구간 90% 이상, 위치 오차 15cm 이내, 방향 오차 10° 이내, 2Hz 이상이에요.

| 결과 | 다음 행동 |
|---|---|
| 특정 구간에서만 끊김 | 그 구간에 포스터나 물건을 두고, 부족하면 마커를 추가해요. 로봇은 일시적 끊김에 대응하도록 만들어져 있어요. |
| 전체적으로 끊기거나 오차가 큼 | 조명과 질감을 점검하고, 그래도 안 되면 마커 방식으로 전환해요. 포즈를 같은 UDP 형식으로 보내면 나머지 코드는 그대로 쓸 수 있어요. |
| 정확하지만 2Hz 미만 | `nFeatures`와 해상도를 낮춰요. 그래도 부족하면 SLAM을 PC로 옮겨요. |

**SLAM을 PC로 옮길 때.** Jetson 쪽 `pose_udp_host`를 `0.0.0.0`으로 바꾸고, PC에서 `python run.py relay --transform slam_to_map.json --target-host <Jetson IP>`를 실행해요. 카메라 영상은 GStreamer로 PC에 스트리밍해서 그 파이프라인을 `mono_udp localize`에 넘겨요. 지연이 늘어나니 주행 속도를 낮춰 주세요. 이 구성은 코드로 지원하지만 시험해 보지는 않았어요.

## 2단계: 맵 생성

```
python run.py build-map --log scans/room/scan.jsonl --trajectory scans/room/trajectory.txt --transform slam_to_map.json --out maps/room/map.json
```

`maps/room/map.png`를 열어 확인해요. 흰색은 빈 공간, 검은색은 장애물, 회색은 미확인 영역이고, 흰색이 아닌 곳은 전부 주행 금지로 처리돼요. 초음파 맵은 거칠어서 이미지 편집기로 다듬는 게 좋아요. 8비트 회색조나 RGB PNG로 저장해 주세요(팔레트 PNG는 불가). 통로가 막혔다면 그 구간을 더 스캔하거나 흰색으로 칠해요.

**합격 기준:** 벽 위치 오차 15cm 이내, 실제 통로가 맵에서 막히지 않을 것.

## 3단계: 자율주행

위치 추정을 켠 상태에서 먼저 **짧은 거리**부터 시험해요. 비상시에는 Ctrl+C나 전원 스위치로 멈춰요.

```
python3 run.py real --map maps/room/map.json --goal 1.0 1.0 --confirm-motion
```

**합격 기준:** 무작위 목표 10회 중 8회 이상 20cm 이내 도착, 정면 장애물 충돌 0회.

조정할 값은 주로 `config/robot.json`의 `cruise_speed_mps`, `safety_margin_m`, `stuck_min_progress_m`이에요. 위치 노이즈가 시뮬레이션보다 크면 끼임 오감지가 생길 수 있으니 `stuck_min_progress_m`을 조정해 주세요.

## 4단계: 뷰어 연결

Jetson에서 아래를 실행하면, 같은 네트워크의 브라우저에서 `http://<Jetson IP>:8765/`로 볼 수 있어요. **로그인이 없어서 같은 네트워크의 누구나 로봇에 명령할 수 있으니** 믿을 수 있는 네트워크에서만 쓰세요.

```
python3 run.py real --map maps/room/map.json --serve --host 0.0.0.0 --confirm-motion
```

UE는 `ue/README.md`대로 플러그인을 넣고, 액터의 `ServerUrl`을 `ws://<Jetson IP>:8765/`로 바꾸면 돼요.

**합격 기준:** 표시 지연 300ms 이내, 뷰어 연결이 끊겨도 로봇의 안전 정지 유지.

## 5단계: 통합과 시연

- 정적 장애물과 새로 놓은 장애물을 포함해 전체 시나리오를 20회 반복하고, 실패 원인을 많은 순서로 고쳐요.
- 시연 당일을 대비해 성공 영상을 미리 녹화해요.
- 시간이 남으면 COLMAP 메시나 Twinmotion으로 UE 배경을 꾸며요.
