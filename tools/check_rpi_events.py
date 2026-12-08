"""rpi_events.csv 점검 — 앱 ⑦과 대조할 RPi 쪽 숫자.
사용 (레포 루트): python3 tools/check_rpi_events.py test_logs/*/rpi_events.csv
"""
import csv, re, sys

def runner_expected(after):
    m = re.search(r"power=(\w+) mode=0x(\w\w) eff=0x\w\w common=(\d)", after)
    if not m:
        return None
    power, mode, common = m.group(1), int(m.group(2), 16), int(m.group(3))
    if power != "ON":
        return "park"
    return {0: "home", 1: "sweep" if common > 0 else "home", 2: "track", 3: "body"}[mode]

def pct(v, q):
    v = sorted(v)
    return v[min(len(v) - 1, int(len(v) * q))] if v else None

rx = applied = 0
apply_dt, relay_dt = {"POWER": [], "MODE": [], "WIND": []}, []
bad_runner, relay_late, disconnects = [], [], []
for path in sys.argv[1:]:
    for r in csv.DictReader(open(path, encoding="utf-8-sig")):
        ev, d = r["event"], r["detail"]
        if ev == "cmd_rx":
            rx += 1
        elif ev == "cmd_applied":
            applied += 1
            dt = float(re.search(r"dt=([\d.]+)ms", d).group(1))
            apply_dt[r["char"]].append(dt)
            run = re.search(r"runner=(\S+)", d).group(1)
            exp = runner_expected(d.split("after:")[-1])
            if exp and run != exp:
                bad_runner.append(f"{r['time']} {r['char']} {r['desc']} runner={run} (기대 {exp})")
        elif ev == "relay_applied":
            relay_dt.append(float(re.search(r"dt=([\d.]+)ms", d).group(1)))
            if "미반영" in d:
                relay_late.append(f"{r['time']} {r['desc']} {d}")
        elif ev == "ble_disconnect":
            disconnects.append(r["time"])

print(f"cmd_rx {rx}회 / cmd_applied {applied}회  (앱 전체 명령 수와 비교)")
for k, v in apply_dt.items():
    if v:
        print(f"  {k:5} 수신→적용  n={len(v):3}  p50={pct(v,.5):7.1f}  p95={pct(v,.95):7.1f}  max={max(v):7.1f} ms")
if relay_dt:
    print(f"  릴레이 수신→전환 완료  n={len(relay_dt)}  p50={pct(relay_dt,.5):.1f}  max={max(relay_dt):.1f} ms")
print(f"러너 불일치(에코는 갔지만 모드 미반영 의심): {len(bad_runner)}건")
for s in bad_runner: print("  ", s)
print(f"릴레이 3 s 안에 미반영: {len(relay_late)}건")
for s in relay_late: print("  ", s)
print(f"BLE 끊김: {len(disconnects)}회 {disconnects}")
