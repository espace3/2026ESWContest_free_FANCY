"""
control/region_patrol.py

부위 인식 모드(0x03)의 순수 계산 모듈 — GPIO/BlueZ/카메라를 import하지 않는다.
입력은 프레임별 관측 dict(장부 각도·부위 좌표), 출력은 팬/틸트 목표 각도(degree).
실제 모터 구동은 hardware/stepper.py 몫이다. app/runners.py 의 부위 러너가 쓴다.

  - RegionPatrolScenario: 부위 순환 추적 — 지금 겨누는 부위를 두 축으로 따라간다
  - region_wind_level:    풍속 중재 — 지금 겨누는 부위의 저장 세기

전제: 카메라가 팬·틸트 헤드에 함께 실려 움직인다 (2026-07-10 확정). 그래서 두 축
모두 피드백(상대 보정) 루프다 — 새 목표각 = 현재 장부각 + gain × 오차각,
오차각은 FOV만으로 정해지고 거리에 의존하지 않는다
(docs/tracking_feedback.md 참고).

이력:
  - 2026-09-02  FullBodyScenario + RegionPatrolScenario 두 클래스를 하나로 합침.
  - 2026-11-03  순찰(틸트만 부위별, 팬은 가슴) + 추적 폴백(MotionGate) +
    재조준·재스캔·탐색 상태기계를 걷어내고 "두 축 모두 지금 겨누는 부위를 따라가는"
    단일 루프로 바꿨다. 사람이 움직이면 순찰이 멈추고 폴백으로 넘어갔다 돌아오는
    구조라 따라가는 동안 부위별 바람이 끊겼고, 부위 구분이 틸트 전용이라 누운
    자세(부위가 가로로 늘어섬)를 다루지 못했다. 이전 구현은 git 이력에 있다 —
    `git show 26ec29c:control/region_patrol.py`.
"""

from __future__ import annotations

import math

from control.control_signal import (clamp_angle, compute_pan_angle,
                                    compute_tilt_angle)


class RegionPatrolScenario:
    """관측 dict → (팬, 틸트) 목표각, 또는 None(명령 없음 = 그 자리 유지).

    관측 형식:
    {
      "t": float,             # time.time()
      "pos": (pan, tilt),     # 모터 장부 각도 (°)
      "target_idx": int|None, # 선정된 대상 인덱스 (없으면 None)
      "chest": {cx, cy, visible, paired},   # 어깨 중점 (이번 프레임 원시 관측)
      "regions": {head/upper/lower: {cx, cy, visible}},  # 스무딩 좌표
      "fresh": {head/upper/lower: bool},    # 이번 프레임 실관측 여부
      "torso": {"center": (x, y), "axis": (dx, dy)} | None,
               # 어깨·골반으로 잰 몸통 (이번 프레임, torso_frame()) — 찾기 계산 전용, 선택
    }

    ── 조준 ────────────────────────────────────────────────────────────────
    지금 겨누는 부위(active)의 화면 좌표 (cx, cy)를 조준점(target_cx/cy)에
    놓도록 팬·틸트를 함께 움직인다. 타겟 모드(app/tracking.py)와 같은 식이다.

        팬 목표 = 현재 팬 + gain_pan  × (cx - target_cx) × FOV_H
        틸트 목표 = 현재 틸트 + gain_tilt × (cy - target_cy) × FOV_V

    부위를 가로·세로 좌표 그대로 쓰므로 서 있든 누워 있든 같은 식으로 따라간다.
    서 있으면 부위 간 cx 가 거의 같아 부위 전환은 사실상 틸트만 움직이고,
    누워 있으면 팬이 움직인다.

    좌표는 이번 프레임에 실제로 잡힌 부위(fresh)만 쓴다. 헤드가 움직이는 동안
    화면 좌표는 매 프레임 바뀌므로, 몇 프레임 전 좌표(스무딩 필터가 유예로 들고
    있는 값)는 이미 다른 자리를 가리킨다.

    ── 보이지 않는 부위 ─────────────────────────────────────────────────────
    카메라는 헤드 위에 있어 하체를 겨눌 땐 머리가, 머리를 겨눌 땐 하체가 화면
    밖으로 나가기 쉽다. 겨눌 부위가 안 보이면 estimate 방식에 따라 찾아간다.

    estimate="torso" (기본, 2026-12-08):
        몸통 방향 = 어깨 중점 → 골반 중점 (러너가 매 프레임 obs["torso"] 로 준다,
        torso_frame()). 서거나 앉으면 세로, 누우면 가로다. 무릎이 옆으로 뻗은 앉은
        자세에서도 어깨→골반은 세로라 방향이 오염되지 않는다. 찾는 부위가 안
        보이면 보이는 부위에서 몸통 방향(하체 쪽이면 +, 머리 쪽이면 −)으로 **화면
        끝 바로 바깥**까지만 목표를 잡는다. 상체에서 출발할 땐 조준점(가슴) 대신
        어깨·골반 중앙(옆모습이면 보이는 어깨 하나 + 골반 하나의 중앙)에서 긋는다 — 멀리 외삽하지 않아 크게 튀지 않고,
        부위가 화면에 들어오면 그 프레임부터 실측으로 바뀐다. 어깨·골반이 안
        보이면 마지막 몸통 방향(처음엔 세로 아래)을 쓴다.
        아래 "axis" 방식은 축을 머리→상체·상체→하체로 재서, 앉은 자세(무릎이 옆으로
        뻗음)에서 축이 가로로 누워 하체를 놓치는 순간 헤드가 옆으로 돌아갔다
        (실기 2026-12-08).

    estimate="vertical": 방향을 항상 세로로 둔 torso (누운 자세 미지원).

    estimate="axis" (예전 방식): 보이는 부위에서 **몸 축 벡터**로 위치를 추정:

        부위 위치 = 보이는 부위 + (k[부위] - k[보이는 부위]) × 축 벡터
        k = {머리 0, 상체 1, 하체 1 + lower_ratio}
        축 벡터 = 상체 - 머리 (둘 다 보일 때 측정, EMA)

    벡터라서 방향이 자세를 따라간다 — 누우면 가로가 된다. 가까이 가 실제로
    잡히면 다음 프레임부터 실측 좌표로 바뀌므로 추정은 방향만 맞으면 된다.
    lower_ratio(상체→하체 / 머리→상체 길이비)는 vision/pose_estimate.py 의
    부위 정의(상체 = 어깨 중점 + 0.4 × 머리→어깨, 하체 = 무릎·발목 평균)로
    성인 체형에서 약 4다. 화면 밖으로 크게 넘치는 추정은 어차피 틸트 리밋에
    잘리므로 보수적으로 3을 쓴다.

    ── 확정 부위 기억 ───────────────────────────────────────────────────────
    confirm_frames(3) 프레임 연속 잡힌 부위는 "확정"으로 보고, 그 뒤 안 보여도 찾기로
    넘어가지 않고 마지막 위치를 겨눈다 — 우선순위는 실측 > 기억 > 찾기. 위치는 화면
    좌표가 아니라 그때의 정조준 절대각(현재 팬·틸트 + 오차)으로 기억해, 헤드가
    움직여도 틀어지지 않는다. 앉아 있는 사람은 대부분 가만히 있으므로 기한을 두지
    않고(hold_s=None), 다음 때만 지운다 (2026-12-08):
      - 보이는 확정 부위가 기억에서 move_deg(8°) 넘게 move_frames(5) 연속 벗어남
        = 사람이 움직임 → 전부 지우고 보이는 부위를 실시간으로 따라간다
      - 대상 상실(lost_s) · 대상 교체(러너가 forget() 호출)
    하체가 한 프레임만 빠져도 목표가 화면 끝으로 튀어 틸트가 덜컥거리던 문제의 대책.
    move_deg 는 화면→각도 변환 오차(화각 보정 전 수 °)보다 커야 한다.

    ── 부위 순환 ────────────────────────────────────────────────────────────
    세기가 1 이상인 부위를 PATROL_ORDER(head → upper → lower → upper) 순서로
    돈다. 예외로 머리·하체가 켜지고 상체만 꺼졌으면 상체를 경유한다 — 상체까지는
    바람 0으로 가고, 도착하면 pass_dwell_s(기본 0 = 멈추지 않음) 뒤 다음 부위로.
    그냥 건너뛰면 하체·머리 세기의 바람이 상체를 훑기 때문이다 (_passing).
    한 부위의 슬롯은

        이동: 부위가 조준점 ± arrive_deg 안에 들어오거나 travel_max_s 가 지나면 끝
        체류: 그때부터 dwell_s

    다. 도착 판정 문턱(arrive_deg)은 데드존이 남기는 정지 오차(데드존/gain,
    팬 3.3° · 틸트 1.25°)보다 넉넉히 크게 두고, 그래도 사람이 계속 움직여
    도착이 안 되면 travel_max_s 로 끊는다 — 예전 "도착해야 진행"이 데드존
    정지 오차에 걸려 한 부위에 갇혔던 문제(실기 2026-08-28)를 피한다.
    이동 시간을 모터 속도로 추정하지 않으므로 기어비가 바뀌어도 손댈 게 없다.

    ── 대상 상실 ────────────────────────────────────────────────────────────
    잡힌 부위가 하나도 없으면 명령을 내지 않는다(None → 그 자리 유지, 타겟
    모드와 같다). lost_s 이상 이어지면 상실로 보고, 마지막으로 머리·상체를
    겨누던 각도(home)로 한 번 돌아가 기다린다 — 하체를 겨누던 중 놓치면
    카메라가 바닥을 본 채 멈춰 다시는 사람을 못 잡기 때문이다. 머리·상체를
    겨누다 놓쳤다면 home ≈ 지금 자리라 사실상 그대로 대기다.

    allowed / levels 는 러너가 매 프레임 앱 설정(부위별 세기)으로 갱신한다.
    모든 틸트 목표는 [tilt_min, tilt_max]로 clamp한다 (config.py "limits" —
    상한 +15°는 실측된 기구 파손 한계다).

    step()은 상태 변화 로그를 self.events(문자열 리스트)에 채운다 — 출력은
    호출부 몫.
    """

    REGIONS = ("head", "upper", "lower")
    PATROL_ORDER = ("head", "upper", "lower", "upper")

    def __init__(
        self,
        fov_h_deg: float,
        fov_v_deg: float,
        pan_min: float, pan_max: float,
        tilt_min: float, tilt_max: float,
        gain_pan: float,
        gain_tilt: float,
        target_cx: float,
        target_cy: float,
        invert_pan: bool = False,
        invert_tilt: bool = False,
        dwell_s: float = 2.0,
        pass_dwell_s: float = 0.0,
        arrive_deg: float = 5.0,
        travel_max_s: float = 3.0,
        lost_s: float = 1.0,
        lower_ratio: float = 3.0,
        default_axis: tuple[float, float] = (0.0, 0.15),
        axis_alpha: float = 0.3,
        estimate: str = "torso",
        edge_margin: float = 0.05,
        confirm_frames: int = 3,
        hold_s: float | None = None,
        move_deg: float = 8.0,
        move_frames: int = 5,
    ) -> None:
        if estimate not in ("torso", "vertical", "axis"):
            raise ValueError(f"estimate 는 torso|vertical|axis — {estimate!r}")
        self.estimate = estimate
        self.edge_margin = edge_margin
        # 확정 부위 기억 — confirm_frames 프레임 연속 잡힌 부위는 안 보여도 마지막
        # 절대각(팬·틸트)을 계속 겨눈다. hold_s=None 이면 기한 없이, 사람이 움직였을
        # 때(보이는 부위가 기억에서 move_deg 넘게 move_frames 연속 벗어남)·대상 상실·
        # 대상 교체(forget()) 때만 지운다. 부위별
        # {"goal": (팬, 틸트), "t": 마지막 관측 시각, "streak": 연속 관측, "confirmed": bool}
        self.confirm_frames = confirm_frames
        self.hold_s = hold_s
        self.move_deg = move_deg
        self.move_frames = move_frames
        self._mem: dict[str, dict] = {}
        self._move_count = 0
        # 몸통 방향 (어깨 중점 → 골반 중점, 정규화 좌표). 처음엔 세로 아래.
        self.torso: tuple[float, float] = (0.0, 0.2)
        self._torso_center: tuple[float, float] | None = None   # 이번 프레임 몸통 중앙
        self.fov_h, self.fov_v = fov_h_deg, fov_v_deg
        self.pan_min, self.pan_max = pan_min, pan_max
        self.tilt_min, self.tilt_max = tilt_min, tilt_max
        self.gain_pan, self.gain_tilt = gain_pan, gain_tilt
        self.sign_pan = -1.0 if invert_pan else 1.0
        self.sign_tilt = -1.0 if invert_tilt else 1.0
        self.target_cx, self.target_cy = target_cx, target_cy
        self.dwell_s = dwell_s
        self.pass_dwell_s = pass_dwell_s
        self.arrive_deg = arrive_deg
        self.travel_max_s = travel_max_s
        self.lost_s = lost_s
        self._k = {"head": 0.0, "upper": 1.0, "lower": 1.0 + lower_ratio}
        self.axis_alpha = axis_alpha
        # 머리→상체 벡터 (정규화 좌표). 처음엔 "화면 아래로, 2m 기준 대략" 값.
        self.axis = default_axis

        # 러너가 매 프레임 갱신하는 값들.
        self.allowed: set[str] = set(self.REGIONS)
        self.levels: dict[str, int] = {}

        self.state = "move"            # move | dwell | lost
        self.events: list[str] = []
        # 마지막 조준점 (오버레이용): {"cx", "cy", "estimated", "held", "region"} 또는 None
        self.aim: dict | None = None

        self._i = 0
        self._route_prev: list[str] | None = None
        self._slot_start: float | None = None
        self._dwell_since: float | None = None
        self._miss_since: float | None = None
        self._home: tuple[float, float] | None = None

    # ── 경로 ────────────────────────────────────────────────────────────────

    def _passing(self, region: str) -> bool:
        """꺼진(세기 0) 부위인데 경로에 들르는 경우 — 머리·하체가 켜지고 상체만 꺼진
        때의 상체. 머리↔하체를 오갈 때 어차피 지나가는 자리라, 그냥 지나치면 하체·머리
        세기의 바람이 상체를 훑는다. 대신 상체까지 바람 0으로 가서 pass_dwell_s
        (기본 0 = 멈추지 않음) 뒤 넘어간다 (2026-12-08). 순환 순서상 두 부위
        사이에 끼는 건 상체뿐이라 이 경우만 있다."""
        return (region == "upper" and region not in self.allowed
                and {"head", "lower"} <= self.allowed)

    def _route(self) -> list[str]:
        """켜진 부위만 PATROL_ORDER 순서로 (+ _passing 인 상체). 전부 꺼져 있으면
        상체에 머문다 (바람은 0 — 조준만 유지)."""
        on = [r for r in self.PATROL_ORDER if r in self.allowed or self._passing(r)]
        route = [r for i, r in enumerate(on) if i == 0 or r != on[i - 1]]
        if len(route) > 1 and route[0] == route[-1]:
            route.pop()
        return route or ["upper"]

    def active_region(self) -> str:
        """지금 겨누는 부위. 대상 상실 중에는 '-'."""
        if self.state == "lost":
            return "-"
        route = self._route()
        return route[self._i % len(route)]

    def _sync_route(self) -> list[str]:
        """앱에서 세기를 바꿔 경로가 달라졌으면, 지금 부위가 남아 있을 때 이어간다."""
        route = self._route()
        if route != self._route_prev:
            cur = (self._route_prev[self._i % len(self._route_prev)]
                   if self._route_prev else None)
            if cur in route:
                self._i = route.index(cur)
            else:
                self._i %= len(route)
                self._new_slot()
            self._route_prev = route
        return route

    def _new_slot(self) -> None:
        self._slot_start = None
        self._dwell_since = None
        if self.state == "dwell":
            self.state = "move"

    # ── 좌표 ────────────────────────────────────────────────────────────────

    def _update_axis(self, pts: dict) -> None:
        """머리→상체 벡터를 이번 프레임 관측으로 갱신 (EMA)."""
        if "head" in pts and "upper" in pts:
            vx = pts["upper"][0] - pts["head"][0]
            vy = pts["upper"][1] - pts["head"][1]
        elif "upper" in pts and "lower" in pts:
            span = self._k["lower"] - self._k["upper"]
            vx = (pts["lower"][0] - pts["upper"][0]) / span
            vy = (pts["lower"][1] - pts["upper"][1]) / span
        else:
            return
        n = math.hypot(vx, vy)
        if not 0.02 <= n <= 0.5:      # 오검출 방어 (부위가 겹치거나 튐)
            return
        a = self.axis_alpha
        self.axis = (self.axis[0] + a * (vx - self.axis[0]),
                     self.axis[1] + a * (vy - self.axis[1]))

    def _locate(self, region: str, pts: dict) -> tuple[float, float, str] | None:
        """부위의 화면 좌표. 보이면 실측, 안 보이면 가장 가까운 보이는 부위에서
        축 벡터로 추정. 반환 (cx, cy, 출처 부위) — 출처가 자신이면 실측."""
        if region in pts:
            return pts[region][0], pts[region][1], region
        if not pts:
            return None
        src = min(pts, key=lambda r: abs(self._k[r] - self._k[region]))
        d = self._k[region] - self._k[src]
        if self.estimate in ("torso", "vertical"):
            # 보이는 부위에서 몸통 방향(하체 쪽 +, 머리 쪽 −)으로 화면 끝 바로 바깥까지.
            # vertical 은 방향을 항상 세로 아래로 둔 것과 같다.
            vx, vy = self.torso if self.estimate == "torso" else (0.0, 1.0)
            n = math.hypot(vx, vy)
            if n < 1e-6:
                vx, vy, n = 0.0, 1.0, 1.0
            s = 1.0 if d > 0 else -1.0
            vx, vy = s * vx / n, s * vy / n
            x, y = pts[src]
            if src == "upper" and self._torso_center is not None:
                # 상체 조준점(가슴)은 몸통 위쪽이라 거기서 그으면 몸 밖으로 빗나가기
                # 쉽다 — 출발점만 어깨·골반 중앙으로 (조준점은 그대로).
                x, y = self._torso_center
            return (*self._to_edge(x, y, vx, vy), src)
        return (pts[src][0] + d * self.axis[0],
                pts[src][1] + d * self.axis[1], src)

    def _to_edge(self, x: float, y: float, vx: float, vy: float) -> tuple[float, float]:
        """(x, y)에서 (vx, vy) 방향으로 나아가 화면(± edge_margin) 밖으로 나가는 첫 점."""
        m = self.edge_margin
        steps = []
        for p, v in ((x, vx), (y, vy)):
            if v > 1e-9:
                steps.append((1.0 + m - p) / v)
            elif v < -1e-9:
                steps.append((-m - p) / v)
        k = max(0.0, min(steps)) if steps else 0.0
        return x + k * vx, y + k * vy

    def _update_torso(self, torso: tuple[float, float] | None) -> None:
        """어깨 중점 → 골반 중점 벡터로 몸통 방향을 갱신 (EMA)."""
        if torso is None:
            return
        n = math.hypot(*torso)
        if not 0.02 <= n <= 0.8:     # 오검출 방어 (어깨·골반이 겹치거나 튐)
            return
        a = self.axis_alpha
        self.torso = (self.torso[0] + a * (torso[0] - self.torso[0]),
                      self.torso[1] + a * (torso[1] - self.torso[1]))

    def forget(self, why: str = "") -> None:
        """부위 기억을 전부 지운다 (사람이 움직임·대상 교체·상실)."""
        if any(m.get("confirmed") for m in self._mem.values()) and why:
            self.events.append(f"기억 초기화 — {why}")
        self._mem.clear()
        self._move_count = 0

    def _remember(self, pts: dict, cur_pan: float, cur_tilt: float, t: float) -> None:
        """이번 프레임에 잡힌 부위의 '정조준 절대각'(현재각 + 오차)을 기억한다.
        화면 좌표가 아니라 절대각이라, 헤드가 움직여도 기억한 위치가 틀어지지 않는다.
        보이는 확정 부위가 기억에서 move_deg 넘게 move_frames 연속 벗어나면 사람이
        움직인 것으로 보고 기억을 전부 지운다 — 그 뒤엔 보이는 부위를 실시간으로 따라간다."""
        goals = {r: (cur_pan + e[0], cur_tilt + e[1])
                 for r in pts for e in [self._errors(*pts[r])]}
        moved = False
        for r, g in goals.items():
            m = self._mem.get(r)
            if m and m["confirmed"] and m["goal"] is not None and \
                    math.hypot(g[0] - m["goal"][0], g[1] - m["goal"][1]) > self.move_deg:
                moved = True
        self._move_count = self._move_count + 1 if moved else 0
        if self._move_count >= self.move_frames:
            self.forget(f"사람이 움직임 (>{self.move_deg:g}°)")
        for r in self.REGIONS:
            m = self._mem.setdefault(r, {"goal": None, "t": None, "streak": 0,
                                         "confirmed": False})
            if r in pts:
                if m["confirmed"] and self._move_count:
                    # 움직임 판정 대기 중엔 기억을 덮지 않는다 (잡음 한두 프레임이면 유지)
                    m["streak"] += 1
                    continue
                m["goal"] = goals[r]
                m["t"] = t
                m["streak"] += 1
                if m["streak"] >= self.confirm_frames:
                    m["confirmed"] = True
            else:
                m["streak"] = 0
                if (self.hold_s is not None and m["t"] is not None
                        and t - m["t"] > self.hold_s):
                    m["confirmed"] = False

    def _held(self, region: str, t: float) -> tuple[float, float] | None:
        m = self._mem.get(region)
        if not (m and m["confirmed"] and m["t"] is not None):
            return None
        if self.hold_s is not None and t - m["t"] > self.hold_s:
            return None
        return m["goal"]

    def _aim_at(self, region: str, pts: dict, cur_pan: float, cur_tilt: float,
                t: float) -> tuple[float, float, str, float, float]:
        """(cx, cy, 출처, 팬 오차, 틸트 오차). 출처: 부위 자신 = 실측, "hold" = 확정
        부위의 마지막 절대각 고수, 그 밖 = 그 부위에서 찾기(추정)."""
        if region not in pts:
            goal = self._held(region, t)
            if goal is not None:
                ep, et = goal[0] - cur_pan, goal[1] - cur_tilt
                # 오버레이용 화면 위치 (직선 근사)
                cx = self.target_cx + self.sign_pan * ep / self.fov_h
                cy = self.target_cy + self.sign_tilt * et / self.fov_v
                return cx, cy, "hold", ep, et
        cx, cy, src = self._locate(region, pts)
        ep, et = self._errors(cx, cy)
        return cx, cy, src, ep, et

    def _errors(self, cx: float, cy: float) -> tuple[float, float]:
        ep = self.sign_pan * compute_pan_angle(cx - (self.target_cx - 0.5), self.fov_h)
        et = self.sign_tilt * compute_tilt_angle(cy - (self.target_cy - 0.5), self.fov_v)
        return ep, et

    # ── 메인 스텝 ────────────────────────────────────────────────────────────

    def step(self, obs: dict) -> tuple[float, float] | None:
        self.events = []
        t = obs["t"]
        cur_pan, cur_tilt = obs["pos"]
        route = self._sync_route()

        pts = {}
        if obs["target_idx"] is not None:
            pts = {r: (obs["regions"][r]["cx"], obs["regions"][r]["cy"])
                   for r in self.REGIONS
                   if obs["fresh"].get(r) and obs["regions"][r]["visible"]}

        # ── 대상 없음 ──
        if not pts:
            self.aim = None
            if self._miss_since is None:
                self._miss_since = t
            if self.state != "lost" and t - self._miss_since >= self.lost_s:
                self.state = "lost"
                self._new_slot()
                self.forget("대상 상실")
                where = (f"pan {self._home[0]:+.1f}° tilt {self._home[1]:+.1f}°"
                         if self._home else "현재 자리")
                self.events.append(f"대상 상실 → {where}에서 대기")
            if self.state == "lost" and self._home is not None:
                return self._home
            return None

        self._miss_since = None
        if self.state == "lost":
            self.state = "move"
            self._new_slot()
            self.events.append(f"대상 재획득 → {route[self._i % len(route)]}부터 재개")
        if self.estimate == "axis":
            self._update_axis(pts)
        else:
            tf = obs.get("torso")
            self._update_torso(tf["axis"] if tf else None)
            self._torso_center = tf["center"] if tf else None

        self._remember(pts, cur_pan, cur_tilt, t)
        region = route[self._i % len(route)]
        cx, cy, src, ep, et = self._aim_at(region, pts, cur_pan, cur_tilt, t)

        # ── 슬롯 (이동 → 체류 → 다음 부위) ──
        if self._slot_start is None:
            self._slot_start = t
        if self._dwell_since is None:
            arrived = abs(ep) <= self.arrive_deg and abs(et) <= self.arrive_deg
            if arrived or t - self._slot_start >= self.travel_max_s:
                self._dwell_since = t
                self.state = "dwell"
        dwell = self.pass_dwell_s if self._passing(region) else self.dwell_s
        if (len(route) > 1 and self._dwell_since is not None
                and t - self._dwell_since >= dwell):
            self._i = (self._i + 1) % len(route)
            self._new_slot()
            self._slot_start = t
            region = route[self._i]
            cx, cy, src, ep, et = self._aim_at(region, pts, cur_pan, cur_tilt, t)
            how = ("" if src == region else " (기억 위치)" if src == "hold"
                   else f" (추정←{src})")
            self.events.append(
                f"[aim] {region}{how}"
                f"{' (경유, 바람 0)' if self._passing(region) else ''} "
                f"오차 pan{ep:+.1f}° tilt{et:+.1f}°")

        # 상체의 cx 는 어깨 중점 기반이라, 한쪽 어깨만 잡힌 프레임에선 어깨폭
        # 절반만큼 치우친다 (app/tracking.py chest_point 참고). 그 프레임은 팬을
        # 움직이지 않는다 — 상체를 직접 겨누든 상체에서 추정하든 같다.
        if src == "upper" and not obs["chest"]["paired"]:
            ep = 0.0

        self.aim = {"cx": cx, "cy": cy, "estimated": src != region,
                    "held": src == "hold", "region": region}
        pan_t = clamp_angle(cur_pan + self.gain_pan * ep, self.pan_min, self.pan_max)
        tilt_t = clamp_angle(cur_tilt + self.gain_tilt * et, self.tilt_min, self.tilt_max)
        if region in ("head", "upper") and src == region:
            self._home = (pan_t, tilt_t)
        return pan_t, tilt_t


def torso_frame(keypoints: list[dict], conf_thr: float) -> dict | None:
    """어깨·골반으로 잰 몸통 — 찾기 계산 전용 (조준점은 바꾸지 않는다).

      center = 어깨 중점과 골반 중점의 중앙 (정면이면 4점 중앙, 옆모습이면 보이는
               어깨 하나 + 골반 하나의 중앙)
      axis   = 어깨 중점 → 골반 중점 벡터 (서기·앉기는 세로, 누우면 가로)

    어깨·골반이 각각 하나 이상 잡혀야 한다. 없으면 None. 정규화 좌표.
    keypoints 는 vision/pose_estimate.py 형식 (COCO 17, 5·6 어깨, 11·12 골반)."""
    def mid(idxs):
        pts = [(keypoints[i]["x"], keypoints[i]["y"])
               for i in idxs if keypoints[i]["conf"] >= conf_thr]
        if not pts:
            return None
        return (sum(p[0] for p in pts) / len(pts), sum(p[1] for p in pts) / len(pts))
    sh, hip = mid((5, 6)), mid((11, 12))
    if sh is None or hip is None:
        return None
    return {"center": ((sh[0] + hip[0]) / 2, (sh[1] + hip[1]) / 2),
            "axis": (hip[0] - sh[0], hip[1] - sh[1])}


def region_wind_level(scenario: RegionPatrolScenario, levels: dict[str, int],
                      common_level: int = 0) -> int:
    """지금 겨누는 부위의 세기, 겨누는 부위가 없으면(대상 상실) common_level.

    상실 중 공용 세기를 쓰는 건 예전 탐색 상태와 같은 규칙이다
    (실기 2026-08-27: 상태마다 다른 세기를 쓰면 풍속이 튄다).
    """
    region = scenario.active_region()
    if region in levels:
        return levels[region]
    return common_level
