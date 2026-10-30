#!/usr/bin/env python3
"""Deploy Numbers safely, and prove the robot runs what was deployed.

    python tools/deploy.py

1. Refuses while the robot is enabled (or e-stopped: a restart is what clears that, so it says so).
2. Runs `devtools gradle -- deploy` in this checkout, which picks the JDK for the branch.
3. Waits for the robot program to come back and reads /Catalyst/Numbers/Build/Commit, which the build
   compiles in from git, then says whether the robot runs this checkout's commit.

Requests one disabled, target-bound heading checkpoint over NetworkTables, then deploys through
GradleRIO. The robot consumes that checkpoint once; no field position or calibration is restored.
"""
import argparse
import re
import shutil
import subprocess
import sys
import time
import uuid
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
    keep = ntcore.MultiSubscriber(inst, ["/DriverStation/", "/FMSInfo/", "/Catalyst/Numbers/Build/",
                                       "/Catalyst/Numbers/Heading/", "/Catalyst/Numbers/DriverStation/"],
                                  ntcore.PubSubOptions(sendAll=True))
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


def request_heading_checkpoint(inst, target_commit, timeout=3, clock=time.monotonic,
                               sleep=time.sleep, nonce=None):
    """A unique target-bound ACK proves an atomic disabled checkpoint, never a cached heading."""
    prefix = "/Catalyst/Numbers/Heading/"
    if not inst.isConnected():
        raise ValueError("robot disconnected before heading checkpoint; no deploy")
    require_disabled(driver_station_value(lambda key: read(inst, key), "ControlWord"))
    def unavailable(reason):
        if not inst.isConnected():
            raise ValueError("robot disconnected during heading checkpoint; no deploy")
        require_disabled(driver_station_value(lambda key: read(inst, key), "ControlWord"))
        print(f"Heading continuity unavailable: {reason}. Use a camera, auto-start or manual heading "
              "reference; preservation is not claimed. Deployment may continue while disabled.", flush=True)
        return False
    protocol = read(inst, prefix + "RestartProtocol")
    if protocol is None:
        return unavailable("this older robot build has no handoff protocol; first upgrade needs a known reference")
    if type(protocol) is not int or protocol != 1:
        return unavailable("unsupported heading handoff protocol")
    nonce = uuid.uuid4().hex if nonce is None else nonce
    token = f"{nonce}:{target_commit}"
    if not re.fullmatch(r"[0-9a-f]{32}:[0-9a-f]{40}", token):
        raise ValueError("invalid heading handoff nonce or target commit; no deploy")
    if read(inst, prefix + "RestartAck") == token:
        return unavailable("the nonce was already acknowledged and cannot prove a new checkpoint")
    require_disabled(driver_station_value(lambda key: read(inst, key), "ControlWord"))
    if not inst.getEntry(prefix + "RestartRequest").setString(token):
        return unavailable("cannot publish heading handoff request")
    inst.flush()
    deadline = clock() + timeout
    while clock() < deadline:
        if not inst.isConnected():
            raise ValueError("robot disconnected during heading checkpoint; no deploy")
        require_disabled(driver_station_value(lambda key: read(inst, key), "ControlWord"))
        if read(inst, prefix + "RestartAck") == token:
            print("Fresh disabled heading checkpoint acknowledged for this deployment.", flush=True)
            return True
        sleep(.05)
    status = read(inst, prefix + "Status")
    return unavailable(f"fresh disabled heading checkpoint was not acknowledged: {status}")


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--robot", default="10.58.5.2")
    ap.add_argument("--offline", action="store_true", help="Use cached Gradle dependencies without internet")
    ap.add_argument("--driver-station", choices=("ni", "first2027"), default="ni",
                    help="Startup/controller profile; first2027 restores the original DS path")
    ap.add_argument("--ni-controller", choices=("auto", "xbox", "playstation"), default="auto",
                    help="NI controller layout; auto recognizes Xbox and Sony names/types")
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
    gradle_prefix = [devtools, "gradle", "--"] + (["--offline"] if args.offline else [])
    gradle_prefix += [f"-PdriverStation={args.driver_station}", f"-PniController={args.ni_controller}"]
    # Complete compilation before making the short-lived one-shot heading checkpoint.
    if subprocess.run(gradle_prefix + ["assemble"], cwd=ROOT).returncode != 0:
        sys.exit("build FAILED; nothing deployed and no heading handoff requested")
    checkpoint_inst, checkpoint_keep = connect(args.robot, "numbers-heading-deploy", 6)
    try:
        if not checkpoint_inst.isConnected():
            raise ValueError("robot disconnected before deployment; no deploy")
        time.sleep(.3)
        require_disabled(driver_station_value(lambda key: read(checkpoint_inst, key), "ControlWord"))
        request_heading_checkpoint(checkpoint_inst, head)
        require_disabled(driver_station_value(lambda key: read(checkpoint_inst, key), "ControlWord"))
    except ValueError as exc:
        sys.exit(str(exc))
    finally:
        checkpoint_keep.close()
        checkpoint_inst.stopClient()
    gradle_args = gradle_prefix + ["deploy"]
    if subprocess.run(gradle_args, cwd=ROOT).returncode != 0:
        sys.exit("deploy FAILED (see the Gradle output above); the robot keeps its old code")

    print("deployed; waiting for the robot program to restart...", flush=True)
    # The old program can answer for a moment after the deploy, still reporting the old commit, so keep
    # reading until the new commit shows up rather than judging the first answer.
    inst, keep = connect(args.robot, "numbers-deploy", 90)
    end = time.time() + 90
    commit, profile, controller_override, reported_dirty = None, None, None, False
    while time.time() < end:
        if inst.isConnected():
            commit = read(inst, "/Catalyst/Numbers/Build/Commit")
            reported_dirty = bool(read(inst, "/Catalyst/Numbers/Build/Dirty"))
            profile = read(inst, "/Catalyst/Numbers/DriverStation/Profile")
            controller_override = read(inst, "/Catalyst/Numbers/DriverStation/ControllerOverride")
            if commit == head and profile == args.driver_station and controller_override == args.ni_controller:
                break
        time.sleep(0.5)
    inst.stopClient()
    if not commit:
        sys.exit("the robot program has not come back after 90 s: check the DS log")
    if commit != head:
        sys.exit(f"after 90 s the robot still reports {commit[:7]}, not {head[:7]}: the deploy did not take")
    if profile != args.driver_station:
        sys.exit(f"commit matches but Driver Station profile is {profile!r}, expected {args.driver_station!r}")
    if controller_override != args.ni_controller:
        sys.exit(f"controller override is {controller_override!r}, expected {args.ni_controller!r}")
    print(f"robot runs {commit[:7]}{' (with uncommitted changes)' if reported_dirty else ''}, "
          f"{time.time() - started:.0f} s after the deploy started. Ready.")


if __name__ == "__main__":
    main()
