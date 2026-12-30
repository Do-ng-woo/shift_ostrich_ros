# 2호기 하체 모델

설정: `config/hardware_2.yaml`. 기존 `hardware.yaml`은 1호기 전용입니다.

| 모터 ID | 오른다리 | 모터 ID | 왼다리 |
| --- | --- | --- | --- |
| 1 | R_hip_yaw | 6 | L_hip_yaw |
| 2 | R_hip_roll | 7 | L_hip_roll |
| 3 | R_hip_pitch | 8 | L_hip_pitch |
| 4 | R_knee_pitch | 9 | L_knee_pitch |
| 5 | R_ankle_pitch | 10 | L_ankle_pitch |

빌드한 workspace의 `install/setup.bash`를 source한 후 실행합니다. 아래 예시는 이번 검증 빌드 경로입니다.

```bash
source /opt/ros/jazzy/setup.bash
source /tmp/shift_ostrich_hw2_install/setup.bash
ros2 launch shift_ostrich hardware_2.launch.py
```

기본 `mode:=preview`는 모터 연결 없이 RViz와 관절 슬라이더만 실행합니다. 슬라이더 각도 단위는 rad이며 1°=0.0174533 rad입니다. URDF 양의 회전과 실제 회전 방향을 비교하세요. 모델 관절 범위는 학습용이며 실제 기계 한계를 실측한 값이 아닙니다.

실제 모터 상태를 읽으려면 별도 실행합니다. preview와 동시에 실행하지 마세요.

```bash
ros2 launch shift_ostrich hardware_2.launch.py mode:=read config_path:=/home/dongwoo/biped_bike_ws/src/shift_ostrich/config/hardware_2.yaml
```

read 모드는 모드·토크·목표 위치를 쓰지 않습니다. 미보정 시 임시 영점 2048, 방향 +1로 표시되므로 실제 자세 일치가 보장되지 않습니다. bus 장치와 baudrate는 연결 환경에 맞게 설정하세요. 모터 모델은 아직 unknown이며 실제 모델을 확인해 기록하세요.

## 방향 및 영점 저장

RViz/bridge 실행을 종료한 후 로봇을 지지하고 실행합니다.

```bash
python3 hardware/calibrate.py --config config/hardware_2.yaml --interactive
```

`status`로 확인하고, 토크 OFF 상태에서 `hold`로 현재 자세를 유지한 뒤 `jog 1 1`처럼 원시 엔코더 기준 1°씩 비교합니다. 1회 최대 2°, hold 자세에서 총 5° 이내입니다. ID 6도 2호기에서는 왼쪽 hip yaw이므로 정상 조절됩니다.

- 엔코더 증가가 URDF 양의 회전과 같으면 `direction 1 +1`, 반대면 `direction 1 -1`.
- `off` 후 해당 관절을 URDF 0 rad 자세에 정확히 놓고 `zero 1`로 현재 엔코더를 `center_tick`에 저장합니다. zero 명령은 모터를 이동하지 않습니다.
- 각 ID에 반복합니다. direction/zero는 선택한 YAML에만 저장되고 모터의 Drive Mode나 Homing Offset은 바꾸지 않습니다.
- `quit`으로 종료합니다. 설정 변경 후 bridge를 재시작해야 반영됩니다.

변환식: `q_rad = direction * (tick - center_tick) / tick_per_rad`.
`direction`과 `center_tick`은 확인 전 null이며 확인 플래그도 false입니다.

모든 관절의 방향·영점을 저장한 후에만 `mode:=command`를 실행할 수 있습니다. 이 모드는 토크와 슬라이더 명령을 활성화합니다. GUI 초기 목표는 URDF 0 자세이므로 실제 로봇을 해당 자세로 지지한 상태에서 시작하세요. RViz는 실제 측정 자세를 표시하며 명령은 `/hardware_2/joint_commands`, 측정값은 `/hardware_2/joint_states`입니다. 기존 1호기 정책·READY·변신 모션은 2호기에 사용하지 마세요.

## 반복 사용하는 RViz–실물 방향 비교 슬라이더

프로젝트 폴더에서 다음 Python 명령으로 실행합니다. 별도 빌드 없이 소스 파일을 사용합니다.

```bash
python3 assets/lower_body/scripts/run_hardware_2_direction_test.py
```

Arduino Serial Monitor, Dynamixel Wizard, 다른 모터 제어 프로그램과 기존 RViz launch는 종료하세요. Arduino IDE 편집 창은 열어두어도 됩니다. OpenCR USB–Dynamixel 패스스루 펌웨어가 올라가 있어야 합니다.

1. RViz와 전용 슬라이더 창이 열립니다. 시작할 때는 모터에 연결하거나 토크를 켜지 않습니다.
2. 로봇을 지지한 상태에서 **현재 자세 유지 · 토크 ON**을 누릅니다. 모든 모터의 현재 위치를 유지하고 이를 이번 시험의 상대 기준으로 잡습니다.
3. 관절 하나를 +1° 정도 움직입니다. RViz에는 URDF 양의 회전, 실물에는 원시 엔코더 증가를 적용합니다. 최대 ±90°, 목표 속도 최대 15°/s이며 모터 위치 제한 안으로 범위를 줄입니다.
4. 실물 움직임이 RViz와 같으면 **같음 (+1) 저장**, 반대면 **반대 (-1) 저장**을 누릅니다. 원본 `config/hardware_2.yaml`의 해당 ID 방향만 저장합니다. 저장 후에도 시험 슬라이더는 원시 엔코더 방향을 유지합니다.
5. 슬라이더를 0°로 돌리면 시험 시작 자세로 돌아갑니다. **토크 OFF** 또는 창 닫기는 자동 복귀 없이 토크를 해제하므로 계속 지지하세요.

RViz의 0°는 실물의 이번 시험 시작 자세와 대응하는 비교 기준일 뿐, 실제 관절 영점이 일치한다는 뜻은 아닙니다. RViz에는 전송 중인 상대 목표 각도가 표시되며 실제 엔코더 추종 오차를 표시하는 화면은 아닙니다. 이 도구는 `center_tick`·`zero_checked`를 변경하지 않습니다. 방향 저장만으로 일반 `mode:=command`가 활성화되지는 않습니다.

기존 빌드를 사용한다면 다음 launch를 직접 실행할 수 있습니다.

```bash
ros2 launch shift_ostrich hardware_2_direction_test.launch.py \
  config_path:=/home/dongwoo/biped_bike_ws/src/shift_ostrich/config/hardware_2.yaml
```

위치 모드(3)의 토크 OFF 엔코더는 음수/다회전 값으로 읽힐 수 있어, 토크 ON 시의 한 바퀴 위치(`raw % 4096`)를 기준으로 처리합니다. 엔코더 0/4095 경계를 넘어가는 목표는 모터 위치 제한에 따라 제한됩니다.
