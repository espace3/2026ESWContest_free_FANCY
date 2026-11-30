"""
control/control_signal.py

카메라 좌표계 → 모터 제어값 변환 — 순수 계산 모듈.
GPIO/UART/BlueZ 등 하드웨어 라이브러리를 import하지 않습니다.
입력은 vision/ 모듈이 만든 키포인트·정규화 좌표, 출력은 각도(degree) 같은
순수 값입니다. 실제로 모터를 움직이는 코드는
hardware/stepper.py 쪽 몫입니다.

주의: 선풍기 풍속(바람 세기)은 이 모듈이 다루는 대상이 아닙니다 — 풍속은
부위(머리/상체/하체)별로 사용자가 앱에서 BLE로 직접 지정하는 값이라 카메라
쪽과 무관합니다 (그쪽은 hardware/relay.py + BLE 서버가
담당).
"""

from __future__ import annotations


def compute_pan_angle(cx_norm: float, fov_h_deg: float) -> float:
    """정규화된 x좌표(0~1, 0.5=화면 중앙)를 pan 각도(degree)로 변환.

    pan_angle = (pixel_x - frame_center_x) / frame_width * FOV_h_degree
    를 정규화 좌표 기준으로 표현한 것 (cx_norm - 0.5) * fov_h_deg.
    화면 중앙보다 오른쪽(x가 큼)이면 양수를 반환한다.
    """
    return (cx_norm - 0.5) * fov_h_deg


def compute_tilt_angle(cy_norm: float, fov_v_deg: float) -> float:
    """정규화된 y좌표(0~1, 0.5=화면 중앙)를 tilt 각도(degree)로 변환.

    화면 중앙보다 아래(y가 큼)면 양수를 반환한다.
    """
    return (cy_norm - 0.5) * fov_v_deg


def clamp_angle(angle_deg: float, min_deg: float, max_deg: float) -> float:
    """모터 회전 한계 내로 각도를 자른다. (실제 GPIO 호출 전, 순수 계산 단계에서 처리)"""
    return max(min_deg, min(max_deg, angle_deg))


def apply_deadzone(new_angle_deg: float, last_sent_angle_deg: float, deadzone_deg: float) -> float:
    """새로 계산된 각도와 '마지막으로 모터에 실제 전송한' 각도의 차이가
    deadzone_deg 이하면 이전 값을 그대로 반환해 모터를 움직이지 않게 한다.

    포즈 추정 잡음으로 목표 지점이 미세하게 계속 흔들려도(사람은 정지 상태),
    이 함수를 거친 뒤의 값을 모터에 보내면 오차가 임계값을 넘을 때만 실제로
    움직인다. RegionFilter의 EMA는 좌표 추정 자체를 부드럽게 만드는 역할이고,
    이 데드존은 '그 부드러운 값도 여전히 미세하게 흔들릴 때 모터까지 그 흔들림이
    전달되지 않게' 마지막 단계에서 한 번 더 걸러주는 역할이다.

    주의: 상태(마지막 전송 각도)는 호출하는 쪽(예: 메인 루프)이 들고 있다가
    매번 넘겨줘야 한다 — 이 모듈은 순수 함수만 두고 상태를 갖지 않는다.
    """
    if abs(new_angle_deg - last_sent_angle_deg) <= deadzone_deg:
        return last_sent_angle_deg
    return new_angle_deg


class HysteresisDeadzone:
    """축 하나의 히스테리시스 데드존 — 기동 문턱과 정지 문턱을 따로 둔다.

    apply_deadzone 하나만 쓰면 '직전 명령과의 차이 > 데드존'일 때만 새 명령이
    나간다. 사람을 따라 움직이는 중에도 명령 변화가 문턱 아래면 갱신이 멈추고,
    모터는 마지막 명령에 도착해 섰다가 오차가 다시 쌓이면 출발한다 — 조금 가고
    서기를 반복한다. 게다가 정지 오차가 데드존/게인(팬 1.0/0.3 = 3.3°)만큼 남는다.

    그래서 상태를 둔다.
      - 정지 중: |목표 − 현재각| 이 deadzone 을 넘을 때만 기동 (잡음 차단은 그대로).
      - 이동 중: 매 프레임 목표를 갱신하고, |목표 − 현재각| 이
        deadzone × release 아래로 떨어져야 정지.
    목표 = 현재각 + 게인 × 오차 이므로 |목표 − 현재각| = 게인 × |오차|다.
    정지 오차는 deadzone × release / 게인 으로 준다 (팬 1.0×0.3/0.3 = 1°).

    대상이 사라지면 reset() 으로 정지 상태로 되돌린다.
    """

    def __init__(self, deadzone_deg: float, release: float = 0.3,
                 min_step_deg: float = 0.05):
        self.deadzone = deadzone_deg
        self.release = release
        self.min_step = min_step_deg   # 이동 중 이보다 작은 갱신은 생략 (같은 명령 반복 방지)
        self.active = False

    def reset(self) -> None:
        self.active = False

    def update(self, target_deg: float, current_deg: float,
               last_sent_deg: float) -> float:
        """모터로 보낼 각도를 돌려준다. last_sent_deg 를 돌려주면 '보내지 않음'."""
        err = abs(target_deg - current_deg)
        if self.active:
            if err < self.deadzone * self.release:
                self.active = False
                return last_sent_deg
        elif err > self.deadzone:
            self.active = True
        else:
            return last_sent_deg
        if abs(target_deg - last_sent_deg) <= self.min_step:
            return last_sent_deg
        return target_deg
