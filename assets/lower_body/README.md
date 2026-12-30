# 2호기 하체 로봇 에셋

하체 전용 2호기의 URDF, 메시, 관절 설정과 RViz–실물 회전 방향 비교 도구입니다. 기존 전신 로봇(1호기)과 별도로 사용합니다.

## 파일

- `urdf/lower_body.urdf`: 하체 모델. base_link와 양쪽 다리의 10개 회전 관절입니다.
- `meshes/`: URDF가 상대 경로로 참조하는 STL 메시입니다. URDF와 함께 배포해야 합니다.
- `joint_settings.json`, `JOINT_SETUP.md`: 모델 관절축, 학습용 각도 범위와 초기 자세 정보입니다.
- `scripts/run_hardware_2_direction_test.py`: RViz와 방향 비교 GUI 실행 진입점입니다.
- `scripts/hardware_2_direction_test.py`: 현재 실물 자세를 기준으로 모터를 조절하고 방향을 저장하는 GUI입니다.
- 저장소 루트의 `config/hardware_2.yaml`: 2호기의 모터 ID, 회전 방향, 영점과 통신 설정입니다.

스크립트는 저장소의 launch, config, hardware 디렉터리를 함께 사용하므로 이 폴더만 복사하지 말고 저장소 전체를 받으세요.

## 모터 ID와 확인된 방향

골반에서 발목으로 내려가는 순서입니다. 모터는 XL430-W250, 통신은 Dynamixel Protocol 2.0, 기본 포트는 `/dev/opencr`, baudrate는 1,000,000입니다.

| 관절 | 오른다리 ID | 방향 | 왼다리 ID | 방향 |
| --- | --- | --- | --- | --- |
| hip yaw | 1 | -1 | 6 | -1 |
| hip roll | 2 | -1 | 7 | +1 |
| hip pitch | 3 | -1 | 8 | +1 |
| knee pitch | 4 | +1 | 9 | -1 |
| ankle pitch | 5 | -1 | 10 | +1 |

`direction=+1`이면 엔코더 증가와 URDF 양의 회전이 같고, `-1`이면 반대입니다. 위 값은 실물과 RViz를 비교해 확인하고 저장했습니다.

## 실행

Ubuntu / ROS 2 Jazzy 환경과 robot_state_publisher, tf2_ros, rviz2, rclpy, sensor_msgs, dynamixel_sdk, PyYAML, Tkinter가 필요합니다. OpenCR에는 저장소의 `arduino/opencr_usb_to_dxl/` USB–Dynamixel 패스스루 펌웨어 또는 호환 펌웨어를 사용합니다. Arduino IDE의 시리얼 모니터, Dynamixel Wizard와 다른 모터 제어 프로그램은 닫으세요.

저장소 루트에서 실행합니다. 별도 colcon 빌드 없이 소스 파일을 사용합니다.

```bash
python3 assets/lower_body/scripts/run_hardware_2_direction_test.py
```

1. RViz와 슬라이더 창이 열립니다. 실행만으로 모터에 연결하거나 토크를 켜지는 않습니다.
2. 로봇을 지지하고 **현재 자세 유지 · 토크 ON**을 누릅니다.
3. 한 관절씩 슬라이더를 움직여 RViz와 실물의 회전 방향을 비교합니다.
4. 같으면 **같음 (+1) 저장**, 반대면 **반대 (-1) 저장**을 누릅니다. 원본 `config/hardware_2.yaml`에 해당 관절 방향이 저장됩니다.
5. 슬라이더 0°는 이번 시험 시작 자세입니다. **토크 OFF** 또는 창 닫기는 자동 복귀 없이 토크를 해제합니다.

슬라이더는 시작 자세 기준 최대 ±90°, 목표 이동 속도 최대 15°/s입니다. 모터에 설정된 엔코더 위치 제한에 따라 관절별 범위가 줄어듭니다. 실제 기구의 충돌 없는 범위를 뜻하지 않습니다. 위치 모드 3의 토크 OFF 엔코더는 음수/다회전으로 읽힐 수 있으므로 토크 ON의 단일 회전 기준(`raw % 4096`)으로 처리합니다.

시험에서는 저장된 방향과 관계없이 실물 엔코더 증가를 RViz의 URDF 양의 회전과 비교합니다. RViz는 전송 중인 상대 목표각을 표시하며 실제 엔코더 추종 오차를 표시하지 않습니다.

## 기본자세와 영점

사용자가 실물 기본자세와 모델의 관절 0° 자세가 일치함을 확인했습니다. 다만 이 기록 시점의 `hardware_2.yaml`에는 각 모터의 `center_tick`이 아직 null이고 `zero_checked`가 false입니다. 기본자세가 맞는 것과 그 자세의 엔코더 값을 소프트웨어에 기록하는 것은 별개입니다. 방향 비교 GUI는 영점 값을 변경하지 않습니다.

정책 실행 전에 기본자세에서 각 모터의 엔코더 값을 `center_tick`으로 기록해야 합니다. 각도 변환은 다음과 같습니다.

```text
q_rad = direction * (tick - center_tick) / tick_per_rad
```

같은 로봇의 모터 장착과 엔코더 기준이 유지되면 저장된 보정값을 재사용할 수 있습니다. 별도로 조립한 로봇은 방향과 영점을 확인해야 합니다.

## 강화학습과 실물 정책 실행

이 URDF를 시뮬레이터 입력으로 사용할 수 있지만 학습 환경, 제어기, 보상 설정과 필요 시 MJCF 변환은 별도입니다. 이 폴더에는 완성된 MJCF, 학습된 정책 또는 정책 실행기가 포함되어 있지 않습니다.

실물 정책 실행은 관절 순서, 관측값, 행동 스케일/오프셋, 제어 주기, 제어 게인과 출력 제한을 학습 환경과 일치시켜야 합니다. `joint_settings.json`의 각도 범위와 노력/속도 값은 학습용 설정이며 실제 기계 한계나 실측 액추에이터 성능이 아닙니다. 기존 1호기 정책과 READY/변신 모션을 그대로 적용하지 마세요.

추가 하드웨어 모드와 보정 명령은 저장소의 `hardware/HARDWARE_2.md`를 참고하세요.
