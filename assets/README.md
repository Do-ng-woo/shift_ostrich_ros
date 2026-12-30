## 로봇 에셋과 별도 학습

기존 로봇은 `original`, 새 하체 전용 로봇은 `lower_body`로 구분합니다. 모델별로 별도의 학습 설정과 체크포인트를 관리합니다.

| 모델 | 독립 로드용 URDF | 구성 |
| --- | --- | --- |
| original (오리지널) | `assets/original/urdf/original.urdf` | 기존 로봇, 링크 17개·조인트 16개, 약 1.626kg |
| lower_body (하체) | `assets/lower_body/urdf/lower_body.urdf` | 새 하체 모델, 링크 11개·조인트 10개, 약 0.994kg |

각 모델 폴더에 URDF와 해당 STL 메시를 함께 보관합니다. `assets/models.json`은 모델 이름과 경로 목록이며, 현재 웹 컨트롤러가 자동으로 읽는 선택 설정은 아닙니다.

기존 프로그램은 루트의 `urdf/`와 `meshes/`를 계속 사용합니다. 이 경로는 기존 READY·변신 데이터의 해시 검사와 ROS 호출을 유지하기 위한 호환용 원본입니다. 에셋을 추가하면서 이 파일들의 내용은 변경하지 않았습니다.

### 하체 모델로 교체해서 학습하기

MJLab/MuJoCo 학습 프로젝트에서 로봇 에셋의 입력 URDF 경로를 다음 중 하나로 선택합니다.

```text
기존 로봇: assets/original/urdf/original.urdf
하체 로봇: assets/lower_body/urdf/lower_body.urdf
```

위 경로는 이 Windows 저장소 기준입니다. 학습 프로젝트에서 사용할 때는 절대 경로를 지정하거나, 선택한 모델 폴더를 메시까지 통째로 복사합니다. 두 URDF의 메시 경로는 URDF 기준 `../meshes/`입니다.

필요할 때 하체 에셋으로 교체할 수 있습니다. URDF를 바꾼 다음 학습 프로젝트의 MJCF 생성, 발 링크·접촉 형상, 제어 관절, 액추에이터, 초기 자세와 관측·보상 설정도 선택한 모델에 맞춰야 합니다. 이 Windows 저장소는 추론·하드웨어 제어용이며, 이번 정리는 MJLab 학습 파이프라인이나 웹 컨트롤러에 모델 선택 기능을 추가한 것은 아닙니다. 기존 `ground_6700.npz`는 기존 로봇용 정책으로 유지하며, 하체 전용 정책은 별도로 학습하고 별도 이름으로 저장합니다.

### 하체 관절 설정

좌우 동일한 학습용 범위이며 실제 기계적 한계를 실측한 값은 아닙니다.

| 관절 | 최소 | 최대 |
| --- | --- | --- |
| hip yaw | -30° | +30° |
| hip roll | -15° | +15° |
| hip pitch | -45° | +30° |
| knee pitch | -10° | +85° |
| ankle pitch | -45° | +30° |

회전축은 yaw 양쪽 +Z, roll 오른쪽 -X·왼쪽 +X, pitch 양쪽 +Y입니다. READY는 yaw 0°, roll 0°, hip -20°, knee +40°, ankle -20°이며 전체 범위 안에 있습니다. 토크 1.2Nm·속도 5.97rad/s는 기존 MJLab 기준 임시값입니다. 출력물 질량은 PLA·0.2mm 레이어·벽 2줄·채움 15%의 근사치입니다. 세부 설정은 `assets/lower_body/joint_settings.json`과 `JOINT_SETUP.md`에 있습니다.

### 원본과 검증 범위

- `assets/original/urdf/shift_ostrich.urdf`는 기존 URDF의 사본이며, `original.urdf`는 메시 경로를 상대 경로로 바꾼 독립 로드용 파일입니다.
- 기존 URDF가 참조하는 `meshes/collision/` 볼록 껍질 파일이 현재 저장소에 없어서, 독립 파일 `original.urdf`만 대응하는 기존 STL을 충돌 형상으로 사용합니다. 기존 호출용 URDF는 유지했습니다. 학습에서는 모델별 충돌 형상을 다시 구성해야 합니다.
- 기존 에셋과의 바이트 일치, 링크·관절 수, 메시 경로를 확인했습니다. MuJoCo 컴파일과 접촉을 끈 짧은 물리 계산은 통과했습니다. 접촉 안정성·보행·실물 구동은 미검증입니다.

## Windows MuJoCo 모델 검사

MuJoCo는 선택 설치 항목입니다. 설치 후 프로젝트 폴더에서 검사합니다.

```powershell
python -m pip install mujoco
python .\scripts\check_model.py
python .\scripts\check_model.py --model lower_body
```

스크립트는 몸통에 floating base를 추가해 컴파일하고 URDF와 MuJoCo의 총질량·관절축·제한값을 비교합니다. 하체 READY의 범위를 확인한 뒤 접촉을 끈 상태에서 0.2초 자유낙하 계산을 수행합니다. 원본 에셋과 하드웨어는 변경하지 않습니다. 결과는 Git에서 제외되는 `runtime/model_validation.json`에 기록합니다.

MuJoCo 4.2.0에서 두 모델이 위 검사를 통과했습니다. 총질량은 original 1.625585kg, lower_body 0.993747kg입니다. 초기 자세에서 두 모델 모두 메시 접촉 4개가 검출되어, 실제 접촉 형상·충돌 제외 설정·바닥·제어기를 구성한 후 별도로 확인해야 합니다. 이번 검사는 발 접촉 안정성이나 보행 성공 검증이 아닙니다.