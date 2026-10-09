#!/usr/bin/env python3
"""Deploy Numbers safely, and prove the robot runs what was deployed.

    python tools/deploy.py

1. Refuses while the robot is enabled (or e-stopped: a restart is what clears that, so it says so).
2. Runs `devtools gradle -- deploy` in this checkout, which picks the JDK for the branch.
3. Waits for the robot program to come back and reads /Catalyst/Numbers/Build/Commit, which the build
   compiles in from git, then says whether the robot runs this checkout's commit.

Read-only on NetworkTables; the only thing it changes is the code on the robot, through GradleRIO.
Ported from Catalyst X1's.
"""
import argparse
import shutil
import subprocess
import sys
import time
from pathlib import Path
from ds_topics import driver_station_value, valid_control_word

try:
    import ntcore
except ImportError:  # pragma: no cover - depends on the laptop
    sys.exit("deploy needs pyntcore: pip install pyntcore")

ROOT = Path(__file__).resolve().parent.parent


def git(*args):
    out = subprocess.run(["git", *args], cwd=ROOT, capture_output=True, text=True)
    return out.stdout.strip()


def connect(address, name, timeout):
    inst = ntcore.NetworkTableInstance.create()
    inst.startClient4(name)
    inst.setServer(address, ntcore.NetworkTableInstance.kDefaultPort4)
    keep = ntcore.MultiSubscriber(inst, ["/DriverStation/", "/FMSInfo/", "/Catalyst/Numbers/Build/"], ntcore.PubSubOptions(sendAll=True))
    end = time.time() + timeout
    while time.time() < end and not inst.isConnected():
        time.sleep(0.1)
    return inst, keep


def read(inst, key):
    v = inst.getEntry(key).getValue()
    return v.value() if v.isValid() else None


def require_disabled(raw):
    """Fail closed if the published HAL control word cannot prove disabled state."""
    if not valid_control_word(raw):
        raise ValueError("cannot verify disabled state: missing or invalid DriverStation/ControlWord")
    word = int.from_bytes(raw, "little")
    if (word >> 58) & 1:
        raise ValueError("the robot is ENABLED: disable it, then deploy")
    if (word >> 59) & 1:
        raise ValueError("the robot is e-stopped: resolve the stop before deploying")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robot", default="10.58.5.2")
    ap.add_argument("--offline", action="store_true", help="Use cached Gradle dependencies without internet")
    args = ap.parse_args()

    inst, keep = connect(args.robot, "numbers-deploy", 6)
    if not inst.isConnected():
        sys.exit(f"no robot at {args.robot}: nothing to deploy to")
    time.sleep(1.0)
    raw = driver_station_value(lambda key: read(inst, key), "ControlWord")
    try:
        require_disabled(raw)
    except ValueError as exc:
        sys.exit(str(exc))
    before = read(inst, "/Catalyst/Numbers/Build/Commit")
    inst.stopClient()
    del keep

    head = git("rev-parse", "HEAD")
    dirty = bool(git("status", "--porcelain", "--untracked-files=no"))
    print(f"deploying {head[:7]}{' with uncommitted changes' if dirty else ''}"
          f" (robot had {before[:7] if before else 'an unreported build'})", flush=True)

    devtools = shutil.which("devtools") or shutil.which("devtools.cmd")
    if not devtools:
        sys.exit("devtools is not on PATH (it sets the JDK); open a new terminal or see ~/dev/devtools")
    started = time.time()
    gradle_args = [devtools, "gradle", "--"] + (["--offline"] if args.offline else []) + ["deploy"]
    if subprocess.run(gradle_args, cwd=ROOT).returncode != 0:
        sys.exit("deploy FAILED (see the Gradle output above); the robot keeps its old code")

    print("deployed; waiting for the robot program to restart...", flush=True)
    # The old program can answer for a moment after the deploy, still reporting the old commit, so keep
    # reading until the new commit shows up rather than judging the first answer.
    inst, keep = connect(args.robot, "numbers-deploy", 90)
    end = time.time() + 90
    commit, reported_dirty = None, False
    while time.time() < end:
        if inst.isConnected():
            commit = read(inst, "/Catalyst/Numbers/Build/Commit")
            reported_dirty = bool(read(inst, "/Catalyst/Numbers/Build/Dirty"))
            if commit == head:
                break
        time.sleep(0.5)
    inst.stopClient()
    if not commit:
        sys.exit("the robot program has not come back after 90 s: check the DS log")
    if commit != head:
        sys.exit(f"after 90 s the robot still reports {commit[:7]}, not {head[:7]}: the deploy did not take")
    print(f"robot runs {commit[:7]}{' (with uncommitted changes)' if reported_dirty else ''}, "
          f"{time.time() - started:.0f} s after the deploy started. Ready.")


if __name__ == "__main__":
    main()
