# Workspace별 오프셋 & 토크 자동화 구현 계획

## 배경

현재 `SCREW_OFFSET_X/Y/Z`가 전역 상수로 하드코딩되어 있어, workspace마다 다른 오프셋(예: Workspace 1의 Z -30mm)을 반영하지 못함. 또한 J6_TORQUE_THRESHOLD도 workspace마다 다름.

---

## 오프셋 발생 원인 (D435i + M0609)

| 원인 | 특성 | 대응 |
|------|------|------|
| Hand-Eye Calibration 오차 | 모든 workspace 공통, X/Y 주로 발생 | 공통 base offset |
| 깊이 측정 오차 (접근 각도 의존) | workspace마다 다름, 수직면은 오차 큼 | per-workspace 보정 |
| TCP 캘리브레이션 오차 | 공통 | 공통 base offset |

---

## User Review Required

> [!IMPORTANT]
> **힘 접촉 자동 캘리브레이션 사용 여부를 결정해주세요.**
>
> - M0609에는 내장 F/T 센서가 없어 `get_tool_force()` 정밀도가 낮을 수 있음
> - 대신 `get_external_torque()` 또는 `task_compliance_ctrl` 기반 부드러운 접촉 감지 가능
> - 자동 캘리브레이션은 작업 전 나사 한 개에 접촉해 실측 → 오프셋 갱신 방식

> [!WARNING]
> 자동 캘리브레이션 루틴은 나사 표면에 실제로 접촉하므로, 처음 실행 시 천천히 (vel=10~15) 테스트 필요.

---

## Open Questions

> [!IMPORTANT]
> 1. Workspace 1의 Z -30mm 오프셋: 실측 측정값인가요, 아니면 대략적인 추정값인가요?
> 2. 각 workspace마다 토크 임계값이 실제로 얼마나 다른가요? (측정값 있으면 공유해주세요)
> 3. 자동 캘리브레이션을 all_check 후 자동으로 수행할지, 아니면 별도 명령("캘리브레이션")으로 수행할지?

---

## Proposed Changes

### 1단계: per-workspace 설정 딕셔너리 (하드코딩 → 구조화)

현재 전역 상수를 workspace별 딕셔너리로 교체합니다.

#### [MODIFY] robot_control_test_fin_5.py — 전역 상수 구간 (53~59줄)

```python
# ==========================================================
# Workspace별 나사 채결 설정
# offset: [dx, dy, dz] (mm) — 카메라 인식 좌표 보정
# torque_threshold: J6 외력 토크 임계값 [N·m]
# ==========================================================
WORKSPACE_CONFIG = {
    "Workspace 1": {
        "offset":           [-10.0, -10.0, -30.0],  # Z -30mm 확인된 오프셋
        "torque_threshold": 0.8,                     # 수직 작업면: 더 높은 토크 필요
    },
    "Workspace 2": {
        "offset":           [-10.0, -10.0,   0.0],
        "torque_threshold": 0.5,
    },
    "Workspace 3": {
        "offset":           [-10.0, -10.0,   0.0],  # 수평면: 기본값
        "torque_threshold": 0.5,
    },
    # 기본값 (정의되지 않은 workspace용)
    "_default": {
        "offset":           [-10.0, -10.0,   0.0],
        "torque_threshold": 0.5,
    },
}
```

`grip_and_tighten()` 호출 시 `current_workspace`를 기준으로 해당 설정을 조회합니다.

---

### 2단계: 힘 접촉 기반 자동 오프셋 캘리브레이션 (선택 사항)

`calibrate_offset(workspace_name)` 함수를 추가합니다.

#### 동작 방식

```
안전 위치에서 출발
    ↓
접근 방향으로 저속 이동 (vel=10, acc=10)
    ↓
50ms마다 get_tool_force() 또는 get_external_torque() 모니터링
    ↓
힘 임계값(예: 5N) 초과 시 → 접촉 감지
    ↓
get_current_posl()로 실제 접촉 위치 기록
    ↓
[실제 접촉 위치] - [DB 좌표] = 실측 오프셋
    ↓
WORKSPACE_CONFIG[ws]["offset"] 자동 갱신 + 로그 출력
```

#### [NEW] `calibrate_offset()` 메서드 (RobotController 클래스 내)

```python
def calibrate_offset(self, workspace_name, ref_screw_pos,
                     contact_force_threshold=5.0,
                     approach_height=100.0):
    """
    나사 한 개에 저속 접근 → 접촉 감지 → 실측 오프셋 자동 계산.
    WORKSPACE_CONFIG[workspace_name]["offset"]를 갱신합니다.

    Args:
        ref_screw_pos: DB에서 가져온 기준 나사의 [x,y,z,rx,ry,rz]
        contact_force_threshold: 접촉 판단 힘 임계값 [N]
    """
    from DSR_ROBOT2 import get_tool_force, get_current_posl, drl_script_stop, DR_HOLD
    # ... (접근 → 힘 감시 → 접촉 위치 기록 → 오프셋 계산)
```

---

### 3단계: grip_and_tighten에서 workspace별 설정 사용

`grip_and_tighten(target_pos, workspace_name)` 시그니처에 `workspace_name` 추가.

```python
# WORKSPACE_CONFIG에서 현재 workspace 설정 조회
cfg = WORKSPACE_CONFIG.get(workspace_name, WORKSPACE_CONFIG["_default"])
dx, dy, dz       = cfg["offset"]
J6_TORQUE_THRESHOLD = cfg["torque_threshold"]

target_pos[0] += dx
target_pos[1] += dy
target_pos[2] += dz
```

---

## Verification Plan

### Automated Tests
- `all_check` → 각 workspace DB 좌표 로드 → grip_and_tighten 호출 시 올바른 offset/torque 사용 확인 (로그)
- 캘리브레이션 루틴: Workspace 1 기준 나사에서 실측 오프셋이 Z ≈ -30mm 근처로 나오는지 확인

### Manual Verification
- Workspace 1에서 나사 채결 시 `[grip] 오프셋 적용: Z=-30.0mm` 로그 확인
- 각 workspace에서 첫 나사 접근 시 그리퍼가 나사에 정확히 위치하는지 육안 확인
