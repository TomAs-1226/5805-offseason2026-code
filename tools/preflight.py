#!/usr/bin/env python3
"""Advisory systems check for Numbers. Read-only: it never publishes a value.

    python tools/preflight.py
    python tools/preflight.py --robot 10.58.5.2 --camera 10.58.5.13 --listen 3

It joins the robot's NetworkTables as the client "numbers-preflight", listens for a few seconds, asks
each Limelight's own HTTP API what it sees, and prints one line per check:

    PASS  fine        WARN  investigate        FAIL  problem found        INFO  context

Findings are advisory: they never gate deployment, robot startup or Driver Station enable. A completed
report exits 0 even if checks fail or cannot run. Every check reads a topic the
robot actually publishes; a topic that is missing is reported as missing, never guessed. Adapted from
Catalyst X1's preflight: the drive guard, the placeholders, the wheel setup and the mechanisms are
Numbers'; turret and align checks are X1's and are gone.
"""
import argparse
import json
import math
import struct
import subprocess
import sys
import time
import urllib.request
from pathlib import Path
from ds_topics import driver_station_value, valid_control_word

try:
    import ntcore
except ImportError:  # pragma: no cover - depends on the laptop
    ntcore = None

# The 2026 REBUILT hub centres (WPILib's 2026-rebuilt-welded layout).
HUB = {"Blue": (4.6255, 4.0346), "Red": (11.9155, 4.0346)}
FIELD_CENTRE = (8.2705, 4.0345)
RED_HUB_TAGS = {2, 3, 4, 5, 8, 9, 10, 11}
BLUE_HUB_TAGS = {18, 19, 20, 21, 24, 25, 26, 27}
# Last confirmed shop address for the fitted rear shooter camera.
from camera_manifest import cameras as camera_plan
CAMERAS = {c['name']: c['address'] for c in camera_plan()}  # side assignments require shop verification
NUMBERS = "/Catalyst/Numbers/"

results = []


def report(level, name, detail):
    results.append((level, name, detail))


def control_word(raw):
    """2027's /DriverStation/ControlWord: a little-endian uint64 (HAL ControlWord.java)."""
    word = int.from_bytes(raw, "little")
    return {
        "mode": {0: "unknown", 1: "auto", 2: "teleop", 3: "utility"}[(word >> 56) & 3],
        "enabled": bool((word >> 58) & 1),
        "estop": bool((word >> 59) & 1),
        "fms": bool((word >> 60) & 1),
        "ds": bool((word >> 61) & 1),
    }


def value(inst, key):
    v = inst.getEntry(key).getValue()
    return v.value() if v.isValid() else None


def check_configured_team(address, expected=5805):
    """Read beta15's configured team. Legacy NT TeamNumber can report a stale zero."""
    try:
        with urllib.request.urlopen(f"http://{address}:4800/api/team", timeout=1.0) as response:
            payload = json.loads(response.read().decode("utf-8"))
        team = payload.get("team_number") if isinstance(payload, dict) else None
        if isinstance(team, str) and team.isdecimal():
            team = int(team)
        if type(team) is not int or not 0 <= team <= 99999:
            raise ValueError("invalid configured team")
    except (OSError, ValueError, TypeError):
        report("INFO", "team number", "configured team unknown: Systemcore HTTP status unavailable; "
               "legacy NT TeamNumber is not authoritative")
        return
    if team == expected:
        report("PASS", "team number", f"Systemcore configured team {team} (HTTP)")
    else:
        report("WARN", "team number", f"Systemcore configured team {team} (HTTP); expected {expected}. "
               "Verify the Systemcore configuration.")


def check_robot(args):
    if ntcore is None:
        report("WARN", "robot check unavailable", "install pyntcore on this laptop: pip install pyntcore")
        return None
    inst = ntcore.NetworkTableInstance.create()
    inst.startClient4("numbers-preflight")
    inst.setServer(args.robot, ntcore.NetworkTableInstance.kDefaultPort4)
    everything = ntcore.MultiSubscriber(inst, [""], ntcore.PubSubOptions(sendAll=True))
    deadline = time.time() + 6
    while time.time() < deadline and not inst.isConnected():
        time.sleep(0.05)
    if not inst.isConnected():
        report("FAIL", "robot link", f"no NetworkTables server at {args.robot}:5810. Is the robot on, "
               "the Ethernet cable in, and this laptop on 10.58.5.x?")
        inst.stopClient()
        return None
    report("PASS", "robot link", f"connected to {args.robot}")

    heading = inst.getTopic("/Catalyst/Swerve/HeadingDeg").genericSubscribe(
        ntcore.PubSubOptions(periodic=0.02, sendAll=True, keepDuplicates=True))
    time.sleep(args.listen)
    headings = [v.value() for v in heading.readQueue() if v.isValid()]

    alliance = None
    cw = driver_station_value(lambda key: value(inst, key), "ControlWord")
    if not valid_control_word(cw):
        report("FAIL", "robot program", "missing or invalid /DriverStation/ControlWord: the robot program is not running "
               "(or crashed on boot). Check the DS log - a CAN id claimed twice stops it at boot, by name.")
    else:
        w = control_word(cw)
        if w["estop"]:
            report("FAIL", "e-stop", "the robot is E-STOPPED. On Systemcore that latches until the robot "
                   "program restarts. (The 2027 DS e-stops on the space bar even when unfocused.)")
        else:
            report("PASS", "e-stop", "clear")
        if not w["ds"]:
            report("WARN", "driver station", "no DS attached. Open the FIRST Driver Station.")
        else:
            report("PASS", "driver station", f"attached, {w['mode']}, {'ENABLED' if w['enabled'] else 'disabled'}")
        if w["enabled"]:
            report("WARN", "enabled", "the robot is enabled. Nothing here moves it, but do not deploy now.")

    red = driver_station_value(lambda key: value(inst, key), "IsRedAlliance")
    station = driver_station_value(lambda key: value(inst, key), "StationNumber")
    if red is not None:
        alliance = "Red" if red else "Blue"
        report("INFO", "alliance", f"{alliance} {station if station is not None else ''}".strip())

    # ---- the drive guard: the first thing to know about Numbers during bring-up
    allowed = value(inst, NUMBERS + "DriveGuard/DriveAllowed")
    message = value(inst, NUMBERS + "DriveGuard/Message")
    if allowed is None:
        report("WARN", "drive guard", "not published (code older than the drive guard?)")
    elif not allowed:
        report("FAIL", "drive guard", message or "the drivetrain refuses to drive")
    elif message:
        report("INFO", "drive guard", message)
    else:
        report("PASS", "drive guard", "every drivetrain constant is measured")
    count = value(inst, NUMBERS + "PlaceholderCount")
    if count:
        names = value(inst, NUMBERS + "Placeholders") or []
        report("INFO", "placeholders", f"{count} left: {', '.join(names[:8])}{' ...' if len(names) > 8 else ''}")
    elif count == 0:
        report("PASS", "placeholders", "none left")

    volts = next((v for v in (value(inst, k) for k in (
        NUMBERS + "BatteryVolts", "/Catalyst/Brownout/MeasuredVoltage",
        "/Catalyst/Systemcore/BatteryVolts")) if isinstance(v, float) and v > 0), None)
    if volts is None:
        report("WARN", "battery", "no battery voltage published")
    elif volts < 11.8:
        report("FAIL", "battery", f"{volts:.2f} V at rest. Swap the battery before driving.")
    elif volts < 12.4:
        report("WARN", "battery", f"{volts:.2f} V at rest. Fine for a short test; swap soon.")
    else:
        report("PASS", "battery", f"{volts:.2f} V")

    if value(inst, "/Catalyst/Systemcore/BrownedOut"):
        report("FAIL", "brownout", "Systemcore reports a brownout right now")
    if value(inst, "/Catalyst/Systemcore/CanDown"):
        report("FAIL", "CAN", "a Systemcore CAN bus is down")
    for topic in inst.getTopics("/Catalyst/CAN/Health/"):
        name = topic.getName()
        if name.endswith("/OK") and value(inst, name) is False:
            report("FAIL", "CAN", f"{name.split('/')[-2]} is not reporting OK (for the CANivore: is its IPK "
                   "installed, and does its name match Constants.DRIVETRAIN_BUS?)")
    util = value(inst, "/Catalyst/Systemcore/CanUtilization")
    if util:
        busiest = max(range(len(util)), key=lambda i: util[i])
        level = "WARN" if util[busiest] > 0.7 else "PASS"
        report(level, "CAN load", f"busiest can_s{busiest} at {util[busiest] * 100:.0f}%")

    # ---- every motor the roster knows: "name|bus|id|up"
    rows = value(inst, "/Catalyst/Devices/Motors/Rows") or []
    missing = []
    for row in rows:
        parts = row.split("|")
        if len(parts) >= 4 and parts[-1].lower() not in ("true", "1", "up"):
            missing.append(f"{parts[0]} ({parts[1]} id {parts[2]})")
    if rows:
        if missing:
            report("FAIL", "motors", f"{len(missing)} of {len(rows)} not answering: {', '.join(missing[:6])}"
                   f"{' ...' if len(missing) > 6 else ''}")
        else:
            report("PASS", "motors", f"all {len(rows)} answer")

    verified = value(inst, NUMBERS + "Setup/ModuleCheck/Verified")
    if isinstance(verified, float):
        report("PASS" if verified >= 4 else "INFO", "module check",
               f"{verified:.0f} of 4 modules checked by hand this boot (Setup/ModuleCheck)")
    for module in ("FrontLeft", "FrontRight", "BackLeft", "BackRight"):
        check = value(inst, f"{NUMBERS}Setup/ModuleCheck/{module}") or ""
        if check.startswith("MISMATCH"):
            report("FAIL", "module check", f"{module}: {check}")
        sense = value(inst, f"{NUMBERS}Setup/ModuleCheck/{module}/SteerSense") or ""
        if sense.startswith("REVERSED"):
            report("FAIL", "steer sense", f"{module}: {sense}")
        coupling = value(inst, f"{NUMBERS}Setup/Modules/{module}/CouplingRatio")
        if isinstance(coupling, float) and math.isfinite(coupling):
            report("INFO", "coupling", f"{module} measured {coupling:.2f} (pinion "
                   f"{value(inst, f'{NUMBERS}Setup/Modules/{module}/ImpliedPinionTeeth')}T)")
    for key, label in (("FindMotor/Verdict", "find motor"), ("Setup/ZeroResult", "zero wheels"),
                       ("Setup/Homing", "homing"), ("DriveGuard/LastRefusal", "last refusal")):
        text = value(inst, NUMBERS + key)
        if text:
            report("INFO", label, text)

    # NT4 drops a repeated value at the publisher, so a frozen heading arrives as ONE reading, not as many
    # equal ones. A live Pigeon's heading moves in its last digits on every sample, even at rest.
    if not headings:
        report("WARN", "gyro", "no heading published during the listen window")
    elif len(set(headings)) <= 2:
        report("WARN", "gyro", f"heading frozen at {headings[0]:.3f} deg for {args.listen:.0f} s. A live Pigeon "
               "always jitters slightly; a frozen one has stale CAN frames (check its wiring/termination).")
    else:
        report("PASS", "gyro", f"live ({len(set(headings))} distinct readings in {args.listen:.0f} s)")

    for level_key, level in (("/Catalyst/Alerts/Errors", "FAIL"), ("/Catalyst/Alerts/Warnings", "WARN")):
        for line in value(inst, level_key) or []:
            report(level, "alert", line)
    for topic in inst.getTopics("/Catalyst/Health/"):
        name = topic.getName()
        if name.endswith("/firing") and value(inst, name):
            base = name[: -len("/firing")]
            severity = value(inst, base + "/severity") or "WARN"
            report("FAIL" if severity == "ERROR" else "WARN", "health",
                   f"{value(inst, base + '/description') or base} {value(inst, base + '/detail') or ''}".strip())
    check_configured_team(args.robot)

    pose = value(inst, "/Catalyst/Swerve/Pose")
    if isinstance(pose, (bytes, bytearray)) and len(pose) == 24:
        x, y, rot = struct.unpack("<3d", pose)
        if abs(x) < 0.01 and abs(y) < 0.01:
            report("WARN", "pose", "at (0, 0): never seeded. Show a camera a tag while disabled.")
        elif math.hypot(x - FIELD_CENTRE[0], y - FIELD_CENTRE[1]) < 0.05:
            report("WARN", "pose", "at the field centre: a camera saw a tag it cannot place (field map?)")
        else:
            line = f"({x:.2f}, {y:.2f}) m, heading {math.degrees(rot):.1f} deg"
            if alliance:
                hx, hy = HUB[alliance]
                line += f"; {math.hypot(hx - x, hy - y):.2f} m from the {alliance} hub centre"
            report("PASS", "pose", line)

    for camera in CAMERAS:
        tid = value(inst, f"/{camera}/tid")
        tv = value(inst, f"/{camera}/tv")
        if tv is None:
            report("FAIL", "camera on NT", f"{camera} publishes nothing to the robot")
            continue
        seen = int(tid) if tv and tid is not None and tid >= 0 else None
        report("PASS", "camera on NT", f"{camera}: " + (f"tag {seen} in view" if seen is not None else "up, no tag"))
        if seen is not None and alliance:
            theirs = BLUE_HUB_TAGS if alliance == "Red" else RED_HUB_TAGS
            if seen in theirs:
                report("WARN", "alliance vs tags", f"the DS says {alliance}, but {camera} sees tag {seen} on the "
                       "other alliance's hub. Check the DS alliance before anything aims.")

    manifest = value(inst, "/Catalyst/Tunables/.manifest")
    if manifest:
        try:
            entries = json.loads(manifest)
        except ValueError:
            entries = []
        report("PASS", "tunables", f"{len(entries)} declared for Console")
    else:
        report("WARN", "tunables", "no /Catalyst/Tunables/.manifest: Console cannot show the tunables")

    # The last calibrations this boot, if any ran.
    calibration = value(inst, "/Catalyst/Calibration/WheelRadius/Status")
    if calibration == "done":
        inches = value(inst, "/Catalyst/Calibration/WheelRadius/CorrectedRadiusInches")
        change = value(inst, "/Catalyst/Calibration/WheelRadius/PercentChange")
        if isinstance(inches, float) and isinstance(change, float):
            level = "WARN" if abs(change) > 15 else "INFO"
            report(level, "wheel radius", f"measured {inches:.3f} in, {change:+.1f}% from the code"
                   + (": more than tread wear - check the drive ratio (docs/BRING_UP.md)" if level == "WARN"
                      else ": set TunerConstants' WHEEL_RADIUS_IN to it"))
    elif calibration:
        report("INFO", "wheel radius", f"calibration {calibration}")
    slip = value(inst, "/Catalyst/Calibration/SlipCurrent/Result")
    if slip:
        report("INFO", "slip current", slip)

    deployed = value(inst, NUMBERS + "Build/Commit")
    if deployed:
        head = git_head()
        dirty = value(inst, NUMBERS + "Build/Dirty")
        if head and not head.startswith(deployed[:7]):
            # Commits that touched only the laptop's tools or the docs change nothing on the robot.
            if not dirty and robot_code_same(deployed, head):
                report("PASS", "deployed build", f"{deployed[:7]}; this checkout ({head[:7]}) changed only "
                       "tools or docs since")
            else:
                report("WARN", "deployed build", f"robot runs {deployed[:7]}{' (dirty)' if dirty else ''}, "
                       f"this checkout is {head[:7]}. Deploy if that is not on purpose.")
        else:
            report("PASS", "deployed build", f"{deployed[:7]}{' (dirty)' if dirty else ''}")
    else:
        report("INFO", "deployed build", "the robot does not report its build (code older than the "
               "Build/Commit topic)")

    inst.stopClient()
    return alliance


def robot_code_same(deployed, head):
    """True when nothing the robot runs differs between the two commits; False when it does or git cannot say."""
    try:
        out = subprocess.run(["git", "diff", "--quiet", deployed, head, "--", "src/main", "build.gradle",
                              "settings.gradle", "vendordeps"],
                             cwd=Path(__file__).resolve().parent.parent, capture_output=True, timeout=10)
        return out.returncode == 0
    except (OSError, subprocess.SubprocessError):
        return False


def git_head():
    try:
        out = subprocess.run(["git", "rev-parse", "HEAD"], cwd=Path(__file__).resolve().parent.parent,
                             capture_output=True, text=True, timeout=5)
        return out.stdout.strip() or None
    except (OSError, subprocess.SubprocessError):
        return None


def check_camera(address):
    def get(path):
        with urllib.request.urlopen(f"http://{address}:5807/{path}", timeout=3) as r:
            return json.loads(r.read().decode("utf-8", "replace"))
    try:
        status = get("status")
    except (OSError, ValueError) as e:
        report("FAIL", "camera", f"no answer from http://{address}:5807 ({e.__class__.__name__}). "
               "Power, Ethernet, or its static 10.58.5.x address (Constants.Vision).")
        return
    fps, temp = status.get("fps", 0), status.get("temp", 0)
    level = "PASS" if fps >= 20 and temp < 70 else "WARN"
    report(level, "camera", f"{address}: {status.get('name')} {status.get('pipelineType')} pipeline "
           f"{status.get('pipelineIndex')}, {fps:.0f} fps, {temp:.0f} C")
    try:
        res = get("results")
    except (OSError, ValueError):
        return
    fid = res.get("Fiducial") or []
    if not fid:
        report("INFO", "field map", f"{address}: no tag in view, so tag placement cannot be checked")
    elif (res.get("botpose_tagcount") or 0) == 0:
        report("FAIL", "field map", f"{address}: tags {sorted({f.get('fID') for f in fid})} in view but none "
               "placed: the field map is missing. Upload the 2026 welded field map to the camera.")
    else:
        report("PASS", "field map", f"{address}: {res.get('botpose_tagcount')} tag(s) placed on the field")


def run_systems_check(robot="10.58.5.2", cameras=None, listen=3.0):
    """Return this invocation's advisory findings without writing to the robot or moving it.

    Check failures and diagnostic exceptions become findings. Callers must not use this report as
    permission to enable or as a prerequisite for startup; the Driver Station controls enable.
    """
    results.clear()
    args = argparse.Namespace(robot=robot, listen=listen)
    try:
        check_robot(args)
    except Exception as exc:
        report("WARN", "robot check unavailable", f"diagnostic failed ({exc.__class__.__name__})")
    for address in CAMERAS.values() if cameras is None else cameras:
        try:
            check_camera(address)
        except Exception as exc:
            report("WARN", "camera check unavailable", f"{address}: diagnostic failed ({exc.__class__.__name__})")
    return list(results)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robot", default="10.58.5.2")
    ap.add_argument("--camera", action="append", help="a Limelight's address; repeat for each "
                    "(default: all three planned cameras in Constants.Vision)")
    ap.add_argument("--listen", type=float, default=3.0, help="seconds to watch live signals")
    args = ap.parse_args(argv)

    findings = run_systems_check(args.robot, args.camera, args.listen)

    order = {"FAIL": 0, "WARN": 1, "PASS": 2, "INFO": 3}
    width = max((len(n) for _, n, _ in findings), default=0)
    for level, name, detail in sorted(findings, key=lambda r: order[r[0]]):
        print(f"{level}  {name:<{width}}  {detail}")
    fails = sum(1 for r in findings if r[0] == "FAIL")
    warns = sum(1 for r in findings if r[0] == "WARN")
    print()
    print(f"ADVISORY ({fails} failing, {warns} to look at) - no enable or startup gate")
    print("Reminder: the 2027 DS reads the keyboard globally; typing anywhere while enabled can e-stop.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
