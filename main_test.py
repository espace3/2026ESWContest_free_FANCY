#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
main_test.py - 최종 평가용 실행 파일 (main.py + 측정 로그)

FANCY 최종 평가 실측 기록.xlsx '1_실험절차' 시트의 'main_debug.py'가 이 파일이다.
main.py 를 그대로 돌리되, 세 곳에만 측정 장치를 끼운다. 제어 코드는 한 줄도
복사하지 않았으므로 평가하는 대상은 실제 제품 코드와 같다.

  1. BLE 서비스 (EswFanService 를 상속한 _TestService)
       cmd_rx        명령을 받은 시각·특성·값 (에코 직전)
       cmd_applied   _apply_state 가 끝난 시각 = 새 러너 시작 / 릴레이 목표 설정
       relay_applied 릴레이 워커가 전환(break-before-make)을 마친 시각
       notify_tx     STATUS notify 송신 (에코 0x01, 인식 0x02, 유효 모드 0x03)
  2. 연결 감시 (_watch_connections) — 연결·끊김 시각
  3. 타겟 모드(0x02) 추적 러너 — 디텍터를 감싸 프레임마다 집계 (_TrackMeter)

타겟 모드 측정 (엑셀 '로그 항목' 표의 정의 그대로):
  - 타겟 러너가 시작되면 세션 #n 시작. 첫 인식 성공 프레임에서 '측정 시작'을
    출력하고 그때부터 --measure-s(30) 초를 집계한다. 세션당 한 번만 측정한다 —
    다음 회차는 POWER OFF → ON → 타겟으로 다시 들어온다.
  - 웜업 시간   타겟 러너 시작 ~ 첫 인식 성공 (집계에서 제외)
  - 전체 프레임 30초 동안 추론 루프가 처리한 프레임 수 (infer 호출 수)
  - 미인식      대상이 없거나 조준 부위(가슴 = 어깨 중점)가 conf 문턱 아래인 프레임
  - 평균 fps    전체 프레임 ÷ 30,  최저 fps = 1초 구간 30개의 프레임 수 중 최솟값
  - 대상 전환   선정 대상의 중심이 직전 대상과 DEFAULT_MATCH_RADIUS 이상 떨어진
                횟수 — run_tracking 이 tracker.reset() 하는 조건과 같다
  - 조준 오차   인식 프레임마다 √((Δx·FOV_h)² + (Δy·FOV_v)²),
                Δ = 가슴 원좌표(스무딩 전) − 조준점(--target-cx/cy, 기본 0.5/0.57)
  - 30초 전에 모드가 바뀌거나 전원이 꺼지면 '중단'을 출력한다 (그 회차는 다시).
  대상 선정은 run_tracking 과 같은 함수(select_target)를 같은 입력으로 다시
  불러 재현한다 — 결정적 함수라 결과가 같다.

로그 (펄스 송출 스레드는 로그하지 않는다):
  --log-dir(/dev/shm/fancy_test)/<시각>/ 에 쓰고, 종료 시 --save-dir(test_logs/)로
  복사한다. RAM(tmpfs)에 쓰는 이유는 SD 쓰기 지연이 추론 루프를 흔들지 않게 하려는 것.
    rpi_events.csv     BLE 명령·적용·notify·연결 이벤트 (epoch ms — 앱 로그와 맞춤)
    track_summary.txt  측정 시작 / 요약 / 중단 줄 (터미널 출력과 같다)
    track_summary.csv  요약 한 줄 = 엑셀 ⑥ 한 행 (+ ③의 조준 오차)
    track_frames.csv   측정 구간의 프레임별 기록 (조준 오차 추이 확인용)

실행 (RPi 5, 레포 루트에서 — 인자는 main.py 와 같고 아래 셋이 추가된다):
    python3 main_test.py --axis pantilt --no-window
    python3 main_test.py --axis pantilt --no-window --measure-s 30 --save-dir test_logs

앱 로그와 시각을 맞추려면 RPi와 스마트폰 시계가 모두 NTP 동기화돼 있어야 한다
(`timedatectl` 에서 System clock synchronized: yes 확인).
"""

from __future__ import annotations

import argparse
import csv
import math
import shutil
import sys
import tempfile
import threading
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent))

import main as fan_main                     # noqa: E402  (main.py — 패치 대상)
from config import CFG, MODE_NAMES, WIND_TARGETS   # noqa: E402
from app.tracking import chest_point        # noqa: E402
from app.runners import ModeSupervisor      # noqa: E402
from vision.target_select import (DEFAULT_MATCH_RADIUS, person_center,  # noqa: E402
                                  select_target)

_CHAR_NAMES = {"power": "POWER", "mode": "MODE", "wind": "WIND"}
_NOTIFY_KINDS = {0x01: "echo", 0x02: "recognition", 0x03: "effective_mode", 0x04: "snapshot"}


def _now_ms(t: float) -> int:
    return int(round(t * 1000))


def _iso(t: float) -> str:
    return time.strftime("%H:%M:%S", time.localtime(t)) + f".{int(t * 1000) % 1000:03d}"


def _describe(name: str, value) -> str:
    """명령 값의 사람이 읽는 해석 — 앱 로그의 value 해석과 같은 표기."""
    v = bytes(value)
    if name == "power":
        return "ON" if v[0] else "OFF"
    if name == "mode":
        return MODE_NAMES.get(v[0], f"?{v[0]}")
    target, level = v[0], v[1]
    return f"{WIND_TARGETS.get(target, '?')} {'정지' if level == 0 else f'{level}단'}"


def _percentile(sorted_v: list[float], q: float) -> float:
    """선형 보간 백분위 (numpy.percentile 기본값과 같다)."""
    if not sorted_v:
        return float("nan")
    pos = (len(sorted_v) - 1) * q
    lo = math.floor(pos)
    hi = min(lo + 1, len(sorted_v) - 1)
    return sorted_v[lo] + (sorted_v[hi] - sorted_v[lo]) * (pos - lo)


# ── 로그 파일 ────────────────────────────────────────────────────────────────

class _TestLog:
    """평가 로그 — 여러 스레드(BLE 루프, 러너, 릴레이 대기)가 쓰므로 잠근다."""

    def __init__(self, log_dir: Path) -> None:
        self.dir = log_dir
        self.dir.mkdir(parents=True, exist_ok=True)
        self._lock = threading.Lock()
        # utf-8-sig: 엑셀에서 바로 열어도 한글이 깨지지 않게 BOM을 붙인다.
        self._ev_f = open(self.dir / "rpi_events.csv", "w", encoding="utf-8-sig", newline="")
        self._ev = csv.writer(self._ev_f)
        self._ev.writerow(["t_ms", "time", "event", "char", "value", "desc", "detail"])
        self._sum_txt = open(self.dir / "track_summary.txt", "w", encoding="utf-8")
        self._sum_f = open(self.dir / "track_summary.csv", "w", encoding="utf-8-sig", newline="")
        self._sum = csv.writer(self._sum_f)
        self._sum.writerow(["session", "start_time", "status", "warmup_s", "total_frames",
                            "miss_frames", "recog_rate", "avg_fps", "min_fps",
                            "target_switches", "aim_err_rms_deg", "aim_err_p95_deg",
                            "aim_err_samples", "note"])
        self._fr_f = open(self.dir / "track_frames.csv", "w", encoding="utf-8-sig", newline="")
        self._fr = csv.writer(self._fr_f)
        self._fr.writerow(["session", "t_ms", "rel_s", "recognized", "people", "target_idx",
                           "aim_cx", "aim_cy", "err_x_deg", "err_y_deg", "err_deg",
                           "target_switch", "pan_deg", "tilt_deg"])
        self._fr_flush = 0.0
        # 러너가 끝났을 때 '왜' 끝났는지 — 마지막으로 받은 명령 (중단 사유 표시용)
        self.last_cause = "-"

    def event(self, event: str, char: str = "", value: str = "", desc: str = "",
              detail: str = "", t: float | None = None) -> None:
        t = time.time() if t is None else t
        with self._lock:
            self._ev.writerow([_now_ms(t), _iso(t), event, char, value, desc, detail])
            self._ev_f.flush()

    def summary_text(self, line: str) -> None:
        print(f"\n{line}", flush=True)
        with self._lock:
            self._sum_txt.write(line + "\n")
            self._sum_txt.flush()

    def summary_row(self, row: list) -> None:
        with self._lock:
            self._sum.writerow(row)
            self._sum_f.flush()

    def frame_row(self, row: list) -> None:
        with self._lock:
            self._fr.writerow(row)
            now = time.time()
            if now - self._fr_flush >= 1.0:
                self._fr_f.flush()
                self._fr_flush = now

    def close(self) -> None:
        with self._lock:
            for f in (self._ev_f, self._sum_txt, self._sum_f, self._fr_f):
                try:
                    f.close()
                except Exception:
                    pass


LOG: _TestLog | None = None
MEASURE_S = 30.0


# ── 타겟 모드 측정 ───────────────────────────────────────────────────────────

class _TrackMeter:
    """타겟 러너 세션별 30초 집계 (모듈 docstring '타겟 모드 측정').

    begin/on_frame/end 는 모두 러너 스레드에서 불린다 (잠금 불필요)."""

    def __init__(self, args, axis: str, mc, measure_s: float) -> None:
        self.fov_h, self.fov_v = CFG["fov"]["h"], CFG["fov"]["v"]
        # _make_runner 와 같은 조준 부위 선택 (pantilt/pan 은 가슴)
        self.aim_key = args.region if (axis == "tilt" and args.region != "chest") else "upper"
        self.tx, self.ty = args.target_cx, args.target_cy
        self.conf = args.conf
        self.mc = mc
        self.measure_s = measure_s
        self.n_bins = max(1, math.ceil(measure_s))
        self.session_no = 0
        self.state = "idle"   # idle → waiting → measuring → done

    # 세션 경계 ---------------------------------------------------------------

    def begin(self) -> None:
        self.session_no += 1
        self.t_enter = time.time()
        self.state = "waiting"
        self.prev_center = None
        self.total = self.miss = self.switches = 0
        self.bins = [0] * self.n_bins
        self.errs: list[float] = []
        self.next_progress = 10.0
        LOG.event("track_session_start", detail=f"#{self.session_no}", t=self.t_enter)
        print(f"\n[측정] 타겟 세션 #{self.session_no} 시작 — 사람이 화면에 들어오면 "
              f"측정을 시작합니다", flush=True)

    def end(self) -> None:
        now = time.time()
        if self.state == "measuring":
            if now - self.t0 >= self.measure_s:
                self._finish()      # 카메라가 멎어 마지막 프레임이 안 온 경우
            else:
                self._abort(now)
        elif self.state == "waiting":
            LOG.summary_text(f"[측정] #{self.session_no} 인식 없이 세션 종료 "
                             f"({now - self.t_enter:.1f} s, 원인: {LOG.last_cause})")
            LOG.event("track_session_end", detail=f"#{self.session_no} no-recognition")
        else:
            LOG.event("track_session_end", detail=f"#{self.session_no}")
        self.state = "idle"

    # 프레임 ------------------------------------------------------------------

    def on_frame(self, people: list[dict]) -> None:
        if self.state not in ("waiting", "measuring"):
            return
        t = time.time()

        # 대상 선정 — run_tracking 과 같은 함수·같은 입력 (prev_center 갱신 규칙 포함)
        idx = select_target(people, prev_center=self.prev_center) if people else None
        switched = False
        aim = None
        if idx is not None:
            center = person_center(people[idx])
            if (self.prev_center is not None and center is not None
                    and math.dist(center, self.prev_center) > DEFAULT_MATCH_RADIUS):
                switched = True
            self.prev_center = center
            if self.aim_key == "upper":
                aim = chest_point(people[idx]["keypoints"], self.conf)
            else:
                aim = people[idx]["regions"][self.aim_key]
        recognized = aim is not None and aim["visible"]

        if self.state == "waiting":
            if not recognized:
                return
            self.state = "measuring"
            self.t0 = t
            self.warmup = t - self.t_enter
            switched = False   # 웜업 구간과의 비교는 세지 않는다
            LOG.event("measure_start", detail=f"#{self.session_no} warmup={self.warmup:.2f}s", t=t)
            LOG.summary_text(f"[측정] ▶ 측정 시작 #{self.session_no} "
                             f"({_iso(t)}, 웜업 {self.warmup:.2f} s) — "
                             f"{self.measure_s:g}초 집계 중")

        rel = t - self.t0
        if rel >= self.measure_s:
            self._finish()
            return

        self.total += 1
        self.bins[min(int(rel), self.n_bins - 1)] += 1
        if switched:
            self.switches += 1
        ex = ey = err = None
        if recognized:
            ex = (aim["cx"] - self.tx) * self.fov_h
            ey = (aim["cy"] - self.ty) * self.fov_v
            err = math.hypot(ex, ey)
            self.errs.append(err)
        else:
            self.miss += 1

        pan, tilt = self.mc.current_position()
        LOG.frame_row([
            self.session_no, _now_ms(t), f"{rel:.3f}", int(recognized), len(people),
            "" if idx is None else idx,
            "" if aim is None else f"{aim['cx']:.4f}", "" if aim is None else f"{aim['cy']:.4f}",
            "" if ex is None else f"{ex:.2f}", "" if ey is None else f"{ey:.2f}",
            "" if err is None else f"{err:.2f}", int(switched), f"{pan:.2f}", f"{tilt:.2f}",
        ])

        if rel >= self.next_progress:
            print(f"\n[측정] #{self.session_no} {self.next_progress:.0f}/{self.measure_s:g} s — "
                  f"프레임 {self.total}, 미인식 {self.miss}", flush=True)
            self.next_progress += 10.0

    # 결과 --------------------------------------------------------------------

    def _finish(self) -> None:
        self.state = "done"
        n = self.session_no
        avg_fps = self.total / self.measure_s
        min_fps = min(self.bins)
        rate = (1 - self.miss / self.total) if self.total else float("nan")
        v = sorted(self.errs)
        rms = math.sqrt(sum(e * e for e in v) / len(v)) if v else float("nan")
        p95 = _percentile(v, 0.95)
        LOG.summary_text(
            f"[요약] #{n} 웜업 {self.warmup:.2f}s | 전체 {self.total} | 미인식 {self.miss} "
            f"(인식률 {rate * 100:.1f}%) | 평균 {avg_fps:.1f} fps | 최저 {min_fps} fps | "
            f"대상 전환 {self.switches} | 조준 오차 RMS {rms:.2f}° / 95% {p95:.2f}°")
        LOG.summary_row([n, _iso(self.t0), "OK", f"{self.warmup:.2f}", self.total, self.miss,
                         f"{rate:.4f}", f"{avg_fps:.2f}", min_fps, self.switches,
                         f"{rms:.3f}", f"{p95:.3f}", len(v), ""])
        LOG.event("measure_summary", detail=(
            f"#{n} total={self.total} miss={self.miss} avg_fps={avg_fps:.2f} "
            f"min_fps={min_fps} switches={self.switches} rms={rms:.3f} p95={p95:.3f}"))
        print(f"[측정] #{n} 완료 — 다음 회차는 POWER OFF → ON → 타겟으로 다시 진입",
              flush=True)

    def _abort(self, now: float) -> None:
        n = self.session_no
        elapsed = now - self.t0
        LOG.summary_text(f"[중단] #{n} — {elapsed:.1f} s 시점에 타겟 모드 종료 "
                         f"(원인: {LOG.last_cause}). 이 회차는 다시 측정하세요.")
        LOG.summary_row([n, _iso(self.t0), "ABORT", f"{self.warmup:.2f}", self.total,
                         self.miss, "", "", "", self.switches, "", "", len(self.errs),
                         f"{elapsed:.1f}s, {LOG.last_cause}"])
        LOG.event("measure_abort", detail=f"#{n} elapsed={elapsed:.1f}s cause={LOG.last_cause}")


class _MeasuringDetector:
    """추적 러너의 디텍터 래퍼 — infer 결과를 _TrackMeter 에 보여주고 그대로 돌려준다.
    측정 코드의 예외가 추적 루프를 죽이지 않도록 삼키고 한 번만 알린다."""

    def __init__(self, inner, meter: _TrackMeter) -> None:
        self._d = inner
        self._meter = meter
        self._warned = False

    def infer(self, frame):
        result = self._d.infer(frame)
        try:
            self._meter.on_frame(result.get("people") or [])
        except Exception as e:   # pragma: no cover — 실기 방어
            if not self._warned:
                print(f"\n[측정] 집계 오류 (추적은 계속): {e!r}", flush=True)
                self._warned = True
        return result

    def __getattr__(self, name):
        return getattr(self._d, name)


_orig_make_runner = fan_main._make_runner


def _measured_make_runner(axis, detector, tracker, mc, args, web_state, lease):
    """main.py 의 _make_runner 자리 — 같은 러너를 만들되 측정기를 끼운다."""
    meter = _TrackMeter(args, axis, mc, MEASURE_S)
    inner = _orig_make_runner(axis, _MeasuringDetector(detector, meter), tracker,
                              mc, args, web_state, lease)

    def _run(stop_event):
        meter.begin()
        try:
            inner(stop_event)
        finally:
            meter.end()

    return _run


# ── BLE 서비스 ───────────────────────────────────────────────────────────────

class _TestService(fan_main.EswFanService):
    """EswFanService + 명령 수신·적용 로그. 특성(characteristic)은 재정의하지
    않는다 — bluez_peripheral 이 type(self) 의 멤버를 훑어 상속된 특성을 그대로
    등록한다. 대신 setter 가 부르는 _echo / _apply_state / _notify 를 감싼다."""

    def __init__(self, supervisor, fan):
        super().__init__(supervisor, fan)
        self._pending_cmd = None   # (char, value_hex, desc, t_rx)
        # setter 는 _echo 전에 필드를 이미 바꾼다 — '직전 상태'는 마지막 적용 결과로 둔다.
        self._applied_state = self._state_str()

    def _state_str(self) -> str:
        b = self._body_levels
        return (f"power={'ON' if self._power_on else 'OFF'} mode=0x{self._mode:02X} "
                f"eff=0x{self._effective_mode:02X} common={self._level} "
                f"body={b[0x01]}/{b[0x02]}/{b[0x03]}")

    def _runner_name(self) -> str:
        sup = self._supervisor
        fn = getattr(sup, "_run_fn", None)
        names = {id(sup._track_fn): "track", id(sup._body_fn): "body",
                 id(sup._sweep_fn): "sweep", id(sup._home_fn): "home",
                 id(sup._park_fn): "park"}
        return names.get(id(fn), "?")

    def _echo(self, name, value) -> None:
        # setter 는 값 검증 직후 _echo 를 부른다 — 이 시각이 곧 수신 시각이다.
        t = time.time()
        char = _CHAR_NAMES[name]
        desc = _describe(name, value)
        vhex = fan_main._hex(value)
        self._pending_cmd = (char, vhex, desc, t)
        LOG.last_cause = f"{char} {desc}"
        LOG.event("cmd_rx", char, vhex, desc, detail=f"before: {self._applied_state}", t=t)
        super()._echo(name, value)

    def _apply_state(self) -> int:
        relay_before = (self._fan.current_speed()
                        if hasattr(self._fan, "current_speed") else None)
        level = super()._apply_state()
        t = time.time()
        cmd, self._pending_cmd = self._pending_cmd, None
        runner = self._runner_name()
        self._applied_state = self._state_str()
        body_owned = self._power_on and self._mode == 0x03
        relay_txt = "relay=러너 소유" if body_owned else f"relay_target={level}"
        if cmd is not None:
            char, vhex, desc, t_rx = cmd
            LOG.event("cmd_applied", char, vhex, desc, t=t, detail=(
                f"dt={(t - t_rx) * 1000:.1f}ms runner={runner} {relay_txt} "
                f"after: {self._state_str()}"))
        else:
            char = vhex = desc = ""
            t_rx = t
            LOG.event("state_applied", t=t, detail=(
                f"(연결 끊김 처리) runner={runner} {relay_txt} after: {self._state_str()}"))
        # 릴레이는 논블로킹 워커가 전환한다 — 실제 전환 완료 시각을 따로 남긴다.
        if (not body_owned and relay_before is not None and relay_before != level
                and hasattr(self._fan, "wait_until_applied")):
            threading.Thread(target=self._log_relay_done,
                             args=(char, vhex, desc, t_rx, level), daemon=True).start()
        return level

    def _log_relay_done(self, char, vhex, desc, t_rx, level) -> None:
        ok = self._fan.wait_until_applied(timeout=3.0)
        t = time.time()
        LOG.event("relay_applied", char, vhex, desc, t=t, detail=(
            f"dt={(t - t_rx) * 1000:.1f}ms level={self._fan.current_speed()}"
            + ("" if ok else f" (3s 안에 목표 {level} 미반영)")))

    def _notify(self, payload: bytes) -> None:
        kind = _NOTIFY_KINDS.get(payload[0], "?") if payload else "?"
        LOG.event("notify_tx", value=fan_main._hex(payload), desc=kind)
        super()._notify(payload)


class _TestSupervisor(ModeSupervisor):
    """종료 정리 중에 끝나는 측정 회차의 중단 사유를 '프로그램 종료'로 표시한다."""

    def stop_and_join(self, timeout: float = 10) -> None:
        LOG.last_cause = "프로그램 종료"
        super().stop_and_join(timeout)


async def _watch_connections(bus, service) -> None:
    """app/runners.py _watch_disconnects 와 같은 D-Bus 구독 + 연결·끊김 로그."""
    from dbus_fast.constants import MessageType
    from dbus_fast.message import Message

    await bus.call(Message(
        destination="org.freedesktop.DBus", path="/org/freedesktop/DBus",
        interface="org.freedesktop.DBus", member="AddMatch", signature="s",
        body=["type='signal',interface='org.freedesktop.DBus.Properties',"
              "member='PropertiesChanged',arg0='org.bluez.Device1'"]))

    def _handler(msg):
        if (msg.message_type != MessageType.SIGNAL
                or msg.interface != "org.freedesktop.DBus.Properties"
                or msg.member != "PropertiesChanged"):
            return
        iface, changed, _ = msg.body
        if iface != "org.bluez.Device1" or "Connected" not in changed:
            return
        dev = msg.path.rsplit("/", 1)[-1]
        if changed["Connected"].value:
            print(f"[BLE] 중앙 연결됨 ({dev})")
            LOG.event("ble_connect", detail=dev)
        else:
            print(f"[BLE] 중앙 연결 끊김 ({dev})")
            LOG.event("ble_disconnect", detail=dev)
            LOG.last_cause = "BLE 연결 끊김"
            service.handle_disconnect()

    bus.add_message_handler(_handler)


# ── 진입점 ───────────────────────────────────────────────────────────────────

def _default_log_root() -> Path:
    shm = Path("/dev/shm")
    return (shm if shm.is_dir() else Path(tempfile.gettempdir())) / "fancy_test"


def main() -> None:
    global LOG, MEASURE_S
    pre = argparse.ArgumentParser(add_help=False)
    pre.add_argument("--log-dir", type=Path, default=_default_log_root(),
                     help="로그를 쓸 곳 (기본 /dev/shm/fancy_test — RAM)")
    pre.add_argument("--save-dir", type=Path, default=Path(__file__).parent / "test_logs",
                     help="종료 시 로그를 복사할 곳 (기본 레포/test_logs — SD)")
    pre.add_argument("--measure-s", type=float, default=30.0,
                     help="타겟 모드 측정 구간 (s, 기본 30)")
    mine, rest = pre.parse_known_args()
    if "-h" in rest or "--help" in rest:
        print("main_test.py 전용 인자 (나머지는 main.py 와 같음):")
        print("  --log-dir DIR    로그 위치 (기본 /dev/shm/fancy_test)")
        print("  --save-dir DIR   종료 시 복사할 위치 (기본 test_logs/)")
        print("  --measure-s S    타겟 모드 측정 구간 (기본 30)\n")
        sys.argv = [sys.argv[0]] + rest
        fan_main.main()   # main.py 의 도움말을 출력하고 종료한다
        return
    if mine.measure_s <= 0:
        sys.exit("[ERROR] --measure-s 는 0보다 커야 합니다")
    MEASURE_S = mine.measure_s

    run_dir = mine.log_dir / time.strftime("%Y%m%d_%H%M%S")
    LOG = _TestLog(run_dir)
    LOG.event("program_start", detail=" ".join(sys.argv[1:]))
    print(f"[측정] 로그: {run_dir}  (종료 시 {mine.save_dir}/ 로 복사 — 비정상 종료 시 "
          f"수동으로: cp -r {run_dir} {mine.save_dir}/)")

    # main.py 가 전역 이름으로 찾는 세 자리를 측정판으로 바꾼다.
    fan_main.EswFanService = _TestService
    fan_main._make_runner = _measured_make_runner
    fan_main._watch_disconnects = _watch_connections
    fan_main.ModeSupervisor = _TestSupervisor

    sys.argv = [sys.argv[0]] + rest
    try:
        fan_main.main()
    finally:
        LOG.event("program_end")
        LOG.close()
        try:
            dest = mine.save_dir / run_dir.name
            shutil.copytree(run_dir, dest, dirs_exist_ok=True)
            print(f"[측정] 로그 복사 완료 → {dest}")
        except Exception as e:
            print(f"[측정] 로그 복사 실패 ({e}) — 직접 복사: cp -r {run_dir} {mine.save_dir}/")


if __name__ == "__main__":
    main()
