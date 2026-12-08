#!/usr/bin/env python3
"""
tools/calibrate_fov.py - 화면 좌표 ↔ 실제 각도 보정 측정 (화각 보정)

control/control_signal.py 는 화면 오차를 각도로 바꿀 때 (cx − 0.5) × FOV 직선 비례를
쓴다. 광각(Wide) 렌즈는 가운데와 가장자리의 "화면 1칸당 각도"가 달라서 이 식이
틀리고, 센서 모드를 전체 화각(2304x1296)으로 바꾸면 차이가 더 커진다
(2026-12-08). 이 스크립트는 그 관계를 실측한다.

방법: 사람이 정면에 가만히 앉아 있고, 헤드만 알려진 각도로 돌린다. 사람은 고정이므로
헤드가 θ 만큼 돌면 사람은 화면에서 반대로 θ 만큼 옮겨 보인다. 각 위치에서 머리·상체의
화면 좌표를 평균해 (명령 각도, 화면 좌표) 표를 만들고

    θ = θ0 − (a·u + b·u³)        u = cx − 0.5 (팬) / cy − 0.5 (틸트)

를 최소제곱으로 맞춘다. a 가 가운데의 "화면 1칸당 각도", b 가 가장자리 휨(왜곡)이다.
b = 0 이면 직선 비례(지금 코드)와 같고, 그때 a 가 곧 지금 쓰는 FOV 값에 해당한다.

준비:
  1. 헤드를 정면 0°에 두고 tools/set_origin.py (또는 motor_state.json 이 맞는 상태)
  2. 사람 한 명이 정면 1~1.5 m 에 앉아 **측정이 끝날 때까지 움직이지 않는다**
     (다른 사람은 화면 밖으로)
  3. config camera.sensor_mode 가 측정하려는 모드인지 확인 (시작 로그의 [camera] 센서 모드)

실행 (RPi 5, 레포 루트에서):
    python3 tools/calibrate_fov.py                       # 팬·틸트 둘 다
    python3 tools/calibrate_fov.py --axis pan --out fov_pan.csv
    python3 tools/calibrate_fov.py --pan-angles -40 -30 -20 -10 0 10 20 30 40

출력: 위치별 표(CSV), 직선/3차 맞춤 결과와 잔차(°). 2회 측정해 a·b 가 비슷하면 OK.
끝나면 헤드를 0°로 되돌린다.
"""

from __future__ import annotations

import argparse
import csv
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parent.parent))

import numpy as np                                            # noqa: E402

from config import CFG                                        # noqa: E402
from app.camera import _open_camera, _read_frame, _release_camera  # noqa: E402
from app.tracking import add_state_args, open_motor_from_args      # noqa: E402
from vision.pose_estimate import MoveNetMultiPoseDetector     # noqa: E402

_TRK = CFG["tracking"]
_REGIONS = ("head", "upper")


def measure_at(cam, backend, detector, n_frames: int, drop: int) -> dict:
    """지금 자세에서 n_frames 동안 가장 점수 높은 사람의 머리·상체 좌표 평균."""
    for _ in range(drop):                     # 이동 직후 프레임(흔들림·노출 변화) 버림
        _read_frame(cam, backend)
    acc = {r: [] for r in _REGIONS}
    people_max = 0
    got = 0
    t_end = time.time() + n_frames * 0.25     # 사람이 안 잡히면 무한 대기하지 않게
    while got < n_frames and time.time() < t_end:
        frame = _read_frame(cam, backend)
        if frame is None:
            continue
        people = detector.infer(frame)["people"]
        people_max = max(people_max, len(people))
        if not people:
            continue
        p = max(people, key=lambda q: q["score"])
        for r in _REGIONS:
            g = p["regions"][r]
            if g["visible"]:
                acc[r].append((g["cx"], g["cy"]))
        got += 1
    out = {"frames": got, "people_max": people_max}
    for r in _REGIONS:
        if acc[r]:
            a = np.array(acc[r])
            out[f"{r}_cx"], out[f"{r}_cy"] = a.mean(axis=0)
            out[f"{r}_sd"] = float(a.std(axis=0).max())
            out[f"{r}_n"] = len(acc[r])
        else:
            out[f"{r}_cx"] = out[f"{r}_cy"] = out[f"{r}_sd"] = float("nan")
            out[f"{r}_n"] = 0
    return out


def fit(angles: np.ndarray, coords: np.ndarray) -> dict | None:
    """θ = θ0 − (a·u + b·u³) 를 맞춘다 (u = 좌표 − 0.5). 직선(b=0)도 같이."""
    ok = ~np.isnan(coords)
    if ok.sum() < 4:
        return None
    th, u = angles[ok], coords[ok] - 0.5
    res = {}
    for name, cols in (("직선", [np.ones_like(u), -u]),
                       ("3차", [np.ones_like(u), -u, -u ** 3])):
        A = np.stack(cols, axis=1)
        coef, *_ = np.linalg.lstsq(A, th, rcond=None)
        resid = th - A @ coef
        res[name] = {
            "theta0": float(coef[0]), "a": float(coef[1]),
            "b": float(coef[2]) if len(coef) > 2 else 0.0,
            "rms": float(np.sqrt(np.mean(resid ** 2))),
            "max": float(np.max(np.abs(resid))),
        }
    res["u_range"] = (float(u.min()), float(u.max()))
    return res


def report(axis: str, rows: list[dict], fov_cfg: float) -> None:
    coord = "cx" if axis == "pan" else "cy"
    angles = np.array([r["cmd_deg"] for r in rows], dtype=float)
    print(f"\n── {axis} 맞춤 결과 (config 화각 {fov_cfg:g}°) ──")
    for reg in _REGIONS:
        coords = np.array([r[f"{reg}_{coord}"] for r in rows], dtype=float)
        f = fit(angles, coords)
        if f is None:
            print(f"  {reg}: 유효 위치가 4개 미만 — 맞춤 불가")
            continue
        lo, hi = f["u_range"]
        print(f"  {reg} (화면 범위 u {lo:+.2f} ~ {hi:+.2f})")
        for name in ("직선", "3차"):
            m = f[name]
            extra = f", b = {m['b']:+.1f}°" if name == "3차" else ""
            print(f"    {name}: a = {m['a']:6.1f}°{extra}  → 잔차 RMS {m['rms']:.2f}° / 최대 {m['max']:.2f}°"
                  f"  (사람 위치 θ0 {m['theta0']:+.1f}°)")
        m = f["3차"]
        print(f"    참고: 지금 코드(직선, {fov_cfg:g}°)는 가운데 1칸 = {fov_cfg:g}°, "
              f"실측 가운데 = {m['a']:.1f}°, 가장자리(u=±0.5) 실제 각도 "
              f"{m['a'] * 0.5 + m['b'] * 0.125:.1f}° (코드 계산 {fov_cfg * 0.5:.1f}°)")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--axis", choices=("pan", "tilt", "both"), default="both")
    # ±45° 까지 — 가장자리(u≈±0.45)까지 재야 왜곡(b)이 외삽이 아니라 실측으로 잡힌다
    p.add_argument("--pan-angles", type=float, nargs="+",
                   default=[-45, -40, -30, -20, -10, 0, 10, 20, 30, 40, 45])
    # 틸트는 리밋(-25~+15) 안. 정면 사람의 머리·상체가 화면 안에 남는 범위로.
    p.add_argument("--tilt-angles", type=float, nargs="+",
                   default=[-20, -15, -10, -5, 0, 5, 10, 14])
    p.add_argument("--frames", type=int, default=20, help="위치마다 평균할 프레임 수")
    p.add_argument("--settle", type=float, default=0.8, help="이동 후 대기 (s)")
    p.add_argument("--drop", type=int, default=3, help="대기 후 버릴 프레임 수")
    p.add_argument("--out", default="fov_calib.csv")
    p.add_argument("--model", default="multipose_lightning.tflite")
    p.add_argument("--cam", type=int, default=0)
    p.add_argument("--no-rpicam", dest="rpicam", action="store_false")
    p.add_argument("--dry-run", action="store_true", help=argparse.SUPPRESS)
    add_state_args(p)
    args = p.parse_args()

    lim = CFG["limits"]
    for a in args.pan_angles:
        if not lim["pan"]["min"] <= a <= lim["pan"]["max"]:
            sys.exit(f"[ERROR] 팬 각도 {a} 가 리밋 밖")
    for a in args.tilt_angles:
        if not lim["tilt"]["min"] <= a <= lim["tilt"]["max"]:
            sys.exit(f"[ERROR] 틸트 각도 {a} 가 리밋({lim['tilt']['min']}~{lim['tilt']['max']}) 밖")

    detector = MoveNetMultiPoseDetector(args.model, conf_thr=_TRK["conf"],
                                        min_person_score=_TRK["min_person_score"],
                                        num_threads=_TRK["threads"])
    cam, backend = _open_camera(False, args.cam, use_rpicam=args.rpicam)
    rows: list[dict] = []
    try:
        with open_motor_from_args(args) as mc:
            mc.enable()
            mc.restore_origin()
            plan = []
            if args.axis in ("pan", "both"):
                plan += [("pan", a) for a in args.pan_angles]
            if args.axis in ("tilt", "both"):
                plan += [("tilt", a) for a in args.tilt_angles]
            print(f"[calib] {len(plan)}개 위치 측정 — 사람은 움직이지 마세요")
            for axis, a in plan:
                mc.move_to(a, 0.0) if axis == "pan" else mc.move_to(0.0, a)
                mc.wait_until_idle()
                time.sleep(args.settle)
                m = measure_at(cam, backend, detector, args.frames, args.drop)
                m.update({"axis": axis, "cmd_deg": a})
                rows.append(m)
                print(f"[calib] {axis} {a:+6.1f}°  프레임 {m['frames']:2d}  사람 최대 {m['people_max']}  "
                      f"머리 ({m['head_cx']:.3f}, {m['head_cy']:.3f}) 상체 ({m['upper_cx']:.3f}, "
                      f"{m['upper_cy']:.3f})  흔들림 {max(m['head_sd'], m['upper_sd']):.3f}")
                if m["people_max"] > 1:
                    print("        ⚠ 사람이 2명 이상 잡혔습니다 — 다른 사람은 화면 밖으로")
            mc.move_to(0.0, 0.0)
            mc.wait_until_idle()
    finally:
        _release_camera(cam, backend)

    keys = ["axis", "cmd_deg", "frames", "people_max"] + [
        f"{r}_{k}" for r in _REGIONS for k in ("cx", "cy", "sd", "n")]
    with open(args.out, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        for r in rows:
            w.writerow({k: r.get(k) for k in keys})
    print(f"\n[calib] 저장: {args.out}  (camera.sensor_mode = {CFG['camera'].get('sensor_mode')})")

    for axis, fov in (("pan", CFG["fov"]["h"]), ("tilt", CFG["fov"]["v"])):
        sub = [r for r in rows if r["axis"] == axis]
        if sub:
            report(axis, sub, fov)
    print("\n판정: 3차 잔차 RMS ≤ 1° 이고, 2회 측정한 a·b 가 비슷하면 그 값을 쓴다.")


if __name__ == "__main__":
    main()
