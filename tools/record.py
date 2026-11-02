#!/usr/bin/env python3
"""Record Numbers' drive, heading, vision and manager signals to CSV. Read-only: it never publishes a value.

    python tools/record.py                 every enabled stretch to its own file, until Ctrl-C
    python tools/record.py --seconds 60    one capture of 60 s, starting now, enabled or not

Files land in recordings/<date>/run-<HHMMSS>.csv next to tools/ (git ignores recordings/). When an
enabled stretch ends, tools/run-report.py is run on it, so the numbers are on screen before the robot
is picked up.

The columns are a fixed core plus every topic the robot publishes under the prefixes below, looked up
again at the start of each file, so a signal added to the robot code is recorded without editing this.
Values are written as they arrive: numbers to 4 places, arrays space-separated, structs as hex (the
report decodes them). Ported from Catalyst X1's.
"""
import argparse
import csv
import importlib.util
import sys
import time
from pathlib import Path
from ds_topics import valid_control_word

try:
    import ntcore
except ImportError:  # pragma: no cover - depends on the laptop
    sys.exit("record needs pyntcore: pip install pyntcore")

from camera_manifest import cameras as camera_plan
CAMERAS = [c['name'] for c in camera_plan()]
CORE = [
    "/DriverStation/ControlWord",
    "/FMSInfo/ControlWord",
    "/Catalyst/Swerve/HeadingDeg", "/Catalyst/Physics/PoseArray", "/Catalyst/Swerve/Pose",
    "/Catalyst/Swerve/ChassisVelocities", "/Catalyst/Swerve/ModuleStates", "/Catalyst/Swerve/ModuleTargets",
    *[f"/{c}/{k}" for c in CAMERAS for k in ("tv", "tid", "hb", "rawfiducials", "botpose_orb_wpiblue")],
    *[f"/Catalyst/Vision/{c}/{k}" for c in CAMERAS for k in ("InnovationXY", "InnovationRot", "TagCount", "Status")],
    "/Catalyst/Numbers/Speed", "/Catalyst/Numbers/SpeedScale", "/Catalyst/Numbers/BatteryVolts",
    "/Catalyst/Loop/Robot/AverageMs", "/Catalyst/Systemcore/BatteryVolts",
    # These topics first appear when auto runs. Subscribe before they exist, otherwise a capture
    # started while disabled permanently misses the very blocker/command data it needs to diagnose.
    *[f"/Catalyst/Numbers/Auto/{key}" for key in (
        "Path", "BumpStatus", "HoldingAtGate", "ProgressM", "RequestedVxMps", "RequestedVyMps",
        "PathHeadingDeg", "PhysicalBumpCrossing", "NavigationMotion", "NavigationMotionWhy",
        "Lost", "IntakeBumpReady", "IntakeTucked", "OffPathM")],
]
# The managers and mechanisms, and /Catalyst/Aim/ for when aiming lands.
PREFIXES = ["/Catalyst/RobotManager/", "/Catalyst/HopperManager/", "/Catalyst/Hood/", "/Catalyst/Deploy/",
            "/Catalyst/Intake/", "/Catalyst/Numbers/Intake/", "/Catalyst/Conveyor/",
            "/Catalyst/Numbers/DriverStation/", "/Catalyst/Numbers/Build/",
            "/Catalyst/HubActivity/", "/Catalyst/Aim/", "/Catalyst/Shooter/", "/Catalyst/ShooterPrimary/",
            "/Catalyst/Numbers/Shooter/", "/Catalyst/Numbers/Hopper/",
            "/Catalyst/Numbers/Localization/", "/Catalyst/Numbers/Shared/",
            "/Catalyst/Numbers/Shot/", "/Catalyst/Numbers/Auto/", "/Catalyst/Numbers/Cameras/",
            "/Catalyst/Numbers/DriverView/", "/Catalyst/Vision/Health/", "/Catalyst/Vision/Agreement/",
            "/Catalyst/Feeder/", "/Catalyst/FeederMotor/"]
OUT = Path(__file__).resolve().parent.parent / "recordings"
OPTS = ntcore.PubSubOptions(periodic=0.01, sendAll=True, keepDuplicates=True)


def enabled(value):
    if not value.isValid():
        return False
    raw = value.value()
    return valid_control_word(raw) and bool((int.from_bytes(raw, "little") >> 58) & 1)


def cell(value):
    if not value.isValid():
        return ""
    v = value.value()
    if isinstance(v, (bytes, bytearray)):
        return v.hex()
    if isinstance(v, bool):
        return "True" if v else "False"
    if isinstance(v, float):
        return f"{v:.4f}"
    if isinstance(v, (list, tuple)):
        return " ".join(f"{x:.4f}" if isinstance(x, float) else str(x) for x in v)
    return str(v)


class Capture:
    def __init__(self, inst):
        names = list(CORE)
        for prefix in PREFIXES:
            names += sorted(t.getName() for t in inst.getTopics(prefix) if t.getName() not in names)
        self.names = names
        self.subs = [inst.getTopic(n).genericSubscribe(OPTS) for n in names]
        OUT.joinpath(time.strftime("%Y-%m-%d")).mkdir(parents=True, exist_ok=True)
        self.path = OUT / time.strftime("%Y-%m-%d") / time.strftime("run-%H%M%S.csv")
        self.file = open(self.path, "w", newline="", encoding="utf-8")
        self.out = csv.writer(self.file)
        self.out.writerow(["t", "robot_us"] + names)
        self.inst = inst
        self.t0 = time.time()
        print(f"recording {self.path.relative_to(OUT.parent)} ({len(names)} topics)", flush=True)

    def row(self):
        robot_us = ntcore._now() + (self.inst.getServerTimeOffset() or 0)
        self.out.writerow([f"{time.time() - self.t0:.3f}", robot_us] + [cell(s.get()) for s in self.subs])

    def close(self):
        self.file.close()
        self.subs = []  # pyntcore releases a subscriber when it is garbage collected
        return self.path


def report(path):
    spec = importlib.util.spec_from_file_location("run_report", Path(__file__).with_name("run-report.py"))
    module = importlib.util.module_from_spec(spec)
    try:
        spec.loader.exec_module(module)
        module.print_report(path)
    except Exception as e:  # a report that fails must not stop the recorder
        print(f"(report failed: {e})", flush=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robot", default="10.58.5.2")
    ap.add_argument("--seconds", type=float, help="one fixed capture instead of one file per enable")
    ap.add_argument("--no-report", action="store_true")
    args = ap.parse_args()

    inst = ntcore.NetworkTableInstance.create()
    inst.startClient4("numbers-recorder")
    inst.setServer(args.robot, ntcore.NetworkTableInstance.kDefaultPort4)
    keep = ntcore.MultiSubscriber(inst, [""], ntcore.PubSubOptions(sendAll=True))
    print(f"waiting for {args.robot}...", flush=True)
    while not inst.isConnected():
        time.sleep(0.1)
    time.sleep(1.0)  # let the topic announcements arrive, so the prefixes resolve
    control = inst.getTopic("/DriverStation/ControlWord").genericSubscribe(OPTS)
    legacy_control = inst.getTopic("/FMSInfo/ControlWord").genericSubscribe(OPTS)

    if args.seconds:
        cap = Capture(inst)
        end = time.time() + args.seconds
        while time.time() < end:
            cap.row()
            time.sleep(0.02)
        path = cap.close()
        if not args.no_report:
            report(path)
        return

    print("recording each enable; Ctrl-C to stop", flush=True)
    cap, disabled_since = None, None
    try:
        while True:
            if not inst.isConnected():
                if cap:
                    path = cap.close()
                    cap = None
                    print(f"link lost; saved {path.name}", flush=True)
                time.sleep(0.2)
                continue
            sample = control.get()
            on = enabled(sample if sample.isValid() else legacy_control.get())
            if on and cap is None:
                cap, disabled_since = Capture(inst), None
            if cap:
                cap.row()
                disabled_since = None if on else (disabled_since or time.time())
                if disabled_since and time.time() - disabled_since > 3:
                    path = cap.close()
                    cap = None
                    if not args.no_report:
                        report(path)
            time.sleep(0.02)
    except KeyboardInterrupt:
        if cap:
            print(f"saved {cap.close().name}", flush=True)
    finally:
        keep.close()
        inst.stopClient()


if __name__ == "__main__":
    main()
