#!/usr/bin/env python3
"""Numbers for one or more Numbers recordings, one block per enabled stretch.

    python tools/run-report.py recordings/2026-09-20/run-093012.csv [more.csv ...]

What it measures, and why:
  summary        how long, how far, how fast, the lowest battery, the loop time
  speed scale    how much of the stretch Physics Core held the driver below full speed, and at what
  managers       where RobotManager and HopperManager spent the stretch, and how many shots started
                 (entries into SCORE) - the first thing to read after a mechanism test
  gyro vs wheels one-second windows where the rotation the wheels report disagrees with the gyro's; the
                 gyro is the truth, so a disagreement means the modules are fighting each other or slipping
  vision         per camera, how much of the time a tag was in view and which tags

Reads recordings from tools/record.py; a signal a recording lacks is left out of the report rather than
guessed. Adapted from Catalyst X1's report: its turret-mode sections are X1's and are gone.
"""
import csv
import math
import struct
import sys
from collections import Counter
from pathlib import Path

from camera_manifest import cameras as camera_plan
CAMERAS = [c['name'] for c in camera_plan()]


def number(s):
    try:
        v = float(s)
    except (TypeError, ValueError):
        return None
    return v if math.isfinite(v) else None


def struct_doubles(hexstr, n):
    if not hexstr or len(hexstr) != n * 16:
        return None
    return struct.unpack(f"<{n}d", bytes.fromhex(hexstr))


def is_enabled(hexstr):
    try:
        raw = bytes.fromhex(hexstr)
        return len(raw) == 8 and bool((int.from_bytes(raw, "little") >> 58) & 1)
    except (ValueError, TypeError):
        return False


def first(row, *keys):
    for k in keys:
        if k in row and row[k] not in ("", None):
            return row[k]
    return None


def stretches(rows):
    """Contiguous enabled runs of rows."""
    out, cur = [], []
    for r in rows:
        control = r.get("/DriverStation/ControlWord")
        if control in (None, ""):
            control = r.get("/FMSInfo/ControlWord", "")
        if is_enabled(control):
            cur.append(r)
        elif cur:
            out.append(cur)
            cur = []
    if cur:
        out.append(cur)
    return [s for s in out if len(s) > 10]


def analyse(rows):
    t = [float(r["t"]) for r in rows]
    duration = t[-1] - t[0]
    dt = [t[i + 1] - t[i] if i + 1 < len(t) else 0.0 for i in range(len(t))]
    lines = []

    speeds, omegas = [], []
    for r in rows:
        cv = struct_doubles(r.get("/Catalyst/Swerve/ChassisVelocities"), 3)
        speeds.append(math.hypot(cv[0], cv[1]) if cv else None)
        omegas.append(cv[2] if cv else None)

    distance, last = 0.0, None
    for r in rows:
        p = r.get("/Catalyst/Physics/PoseArray")
        xy = [number(v) for v in p.split()[:2]] if p else None
        if xy and None not in xy:
            if last:
                step = math.hypot(xy[0] - last[0], xy[1] - last[1])
                distance += step if step < 0.5 else 0.0  # a jump is a reseed, not a drive
            last = xy
    volts = [v for v in (number(first(r, "/Catalyst/Numbers/BatteryVolts", "/Catalyst/Systemcore/BatteryVolts"))
                         for r in rows) if v]
    loop = [v for v in (number(first(r, "/Catalyst/Loop/Robot/AverageMs")) for r in rows) if v]
    head = f"enabled {duration:.1f} s, {distance:.1f} m"
    known = [s for s in speeds if s is not None]
    if known:
        head += f", top {max(known):.2f} m/s"
    if volts:
        head += f", battery low {min(volts):.2f} V"
    if loop:
        head += f", loop {sum(loop) / len(loop):.1f} ms avg ({max(loop):.1f} max)"
    lines.append(head)

    scales = [(number(r.get("/Catalyst/Numbers/SpeedScale")), d) for r, d in zip(rows, dt)]
    held = sum(d for s, d in scales if s is not None and s < 0.99)
    if held > 0.1:
        lowest = min(s for s, _ in scales if s is not None)
        lines.append(f"  speed scale  below full for {held:.1f} s ({held / duration * 100:.0f}%), lowest "
                     f"{lowest * 100:.0f}% - Physics Core's reasons are on /Catalyst/Numbers/PhysicsAdvice")

    for key, label in (("/Catalyst/RobotManager/State", "robot"), ("/Catalyst/HopperManager/State", "hopper")):
        if key not in rows[0]:
            continue
        time_in = Counter()
        entries = Counter()
        previous = None
        for r, d in zip(rows, dt):
            state = r.get(key) or previous
            if not state:
                continue
            time_in[state] += d
            if state != previous:
                entries[state] += 1
            previous = state
        if time_in:
            parts = [f"{s} {sec:.1f}s" for s, sec in time_in.most_common(5)]
            lines.append(f"  {label:<12} " + ", ".join(parts))
        if label == "robot" and entries.get("SCORE"):
            lines.append(f"  shots        {entries['SCORE']} entr{'y' if entries['SCORE'] == 1 else 'ies'} into SCORE")

    windows, fighting, i = 0, 0, 0
    while i < len(rows):
        j, integ = i, 0.0
        while j + 1 < len(rows) and t[j + 1] - t[i] <= 1.0 and omegas[j] is not None and omegas[j + 1] is not None:
            integ += 0.5 * (omegas[j] + omegas[j + 1]) * (t[j + 1] - t[j])
            j += 1
        h0, h1 = number(rows[i].get("/Catalyst/Swerve/HeadingDeg")), number(rows[j].get("/Catalyst/Swerve/HeadingDeg"))
        if t[j] - t[i] > 0.9 and h0 is not None and h1 is not None and abs(integ) > 0.2:
            gyro = math.radians((h1 - h0 + 540) % 360 - 180)
            windows += 1
            if abs(gyro - integ) > 0.25 and abs(gyro - integ) > 0.5 * abs(integ):
                fighting += 1
        i = max(j, i + 1)
    if windows:
        lines.append(f"  gyro/wheels  {fighting} of {windows} turning seconds disagree"
                     + (" (modules fighting or slipping)" if fighting else ""))

    for camera in CAMERAS:
        tv = [number(r.get(f"/{camera}/tv")) for r in rows]
        seen = [v for v in tv if v is not None]
        if not seen:
            continue
        # tv and tid are separate topics and can arrive a frame apart, so a -1 id beside tv 1 is skipped.
        ids = sorted({int(number(r.get(f"/{camera}/tid"))) for r, v in zip(rows, tv)
                      if v == 1 and (number(r.get(f"/{camera}/tid")) or -1) >= 0})
        line = f"  {camera:<18} tag in view {sum(1 for v in seen if v == 1) / len(seen) * 100:.0f}% of the time"
        if ids:
            line += f" (ids {', '.join(map(str, ids))})"
        lines.append(line)
    return lines


def print_report(path):
    path = Path(path)
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    parts = stretches(rows)
    if not parts:
        print(f"{path.name}: no enabled stretch")
        return
    for n, part in enumerate(parts, 1):
        label = path.name if len(parts) == 1 else f"{path.name} #{n}"
        body = analyse(part)
        print(f"{label}  {body[0]}")
        for line in body[1:]:
            print(line)
    sys.stdout.flush()


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    # PowerShell hands a wildcard over unexpanded, so expand it here; bash has already done it.
    import glob
    for arg in sys.argv[1:]:
        for p in sorted(glob.glob(arg)) or [arg]:
            print_report(p)
