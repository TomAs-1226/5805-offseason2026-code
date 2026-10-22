#!/usr/bin/env python3
"""Prepare this Windows laptop's offline field kit from already-downloaded wheels. No robot calls."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parent.parent


def git(directory, *args):
    return subprocess.check_output(['git', '-C', str(directory), *args], text=True).strip()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--wheels', type=Path, required=True, help='Local directory containing pyntcore 2026.2.2 wheels and dependencies')
    ap.add_argument('--destination', type=Path, default=Path.home()/'Desktop/Numbers Field Kit')
    args = ap.parse_args()
    if sys.platform != 'win32' or sys.version_info[:2] != (3, 12):
        raise ValueError('Prepare with the installed Windows Python 3.12 runtime used by the field helpers.')
    wheels = args.wheels.resolve(strict=True)
    dest = args.destination.resolve()
    cached_wheels = dest/'wheels'
    if wheels != cached_wheels and (cached_wheels.is_relative_to(wheels) or wheels.is_relative_to(cached_wheels)):
        raise ValueError('Input wheels and destination wheels must not overlap recursively.')
    if not list(wheels.glob('pyntcore-2026.2.2-*.whl')):
        raise ValueError('Missing cached pyntcore 2026.2.2 wheel; download dependencies before leaving internet.')
    devtools = shutil.which('devtools') or shutil.which('devtools.cmd')
    if not devtools:
        raise ValueError('devtools must be available before preparing the launcher.')
    dest.mkdir(parents=True, exist_ok=True)
    # --no-index forbids package-index access. These packages are local to the kit, not a global install.
    subprocess.run([sys.executable, '-m', 'pip', 'install', '--no-index', '--find-links', str(wheels),
                    '--target', str(dest/'runtime'), '--upgrade', 'pyntcore==2026.2.2'], check=True)
    if wheels != cached_wheels:
        shutil.copytree(wheels, cached_wheels, dirs_exist_ok=True)
    shutil.copy2(ROOT/'docs/FIELD_CALIBRATION.md', dest/'Field Calibration.txt')
    shutil.copy2(ROOT/'docs/FIELD_QUICKSTART.md', dest/'Quick Checklist.txt')
    shutil.copy2(ROOT/'docs/GAMEDAY_2026-10-10.md', dest/'Game Day Checks.txt')
    shutil.copy2(ROOT/'docs/SHOT_INVESTIGATION_2026-10-10.md', dest/'Shot Investigation.txt')
    shutil.copy2(ROOT/'docs/FIVE_MINUTE_SHOT_TUNING.md', dest/'Five Minute Shots.txt')
    shutil.copy2(ROOT/'docs/THREE_CAMERA_SHOP_2026-10-22.md', dest/'Three Camera Shop.txt')
    shutil.copy2(ROOT/'tools/field-assets/FRC2026_WELDED.fmap', dest/'FRC2026_WELDED.fmap')
    launcher = ('@echo off\nsetlocal\n'
                'set "PYTHONPATH=%~dp0runtime"\n'
                f'set "PATH={Path(devtools).parent};%PATH%"\n'
                f'"{sys.executable}" -S "{ROOT / "tools/field_kit.py"}" --kit-root "%~dp0." %*\n'
                'if errorlevel 1 pause\nendlocal\n')
    (dest/'StartFieldKit.cmd').write_text(launcher, encoding='utf-8')
    shot_launcher = launcher.replace(str(ROOT/'tools/field_kit.py'), str(ROOT/'tools/shot_tuning.py')).replace('--kit-root "%~dp0."', '--baseline "%~dp0Shot Baseline.json"')
    (dest/'ShotTuning.cmd').write_text(shot_launcher, encoding='utf-8')
    (dest/'START HERE.txt').write_text(
        'NUMBERS FIELD KIT - prepared for this laptop\n\n'
        'Double-click StartFieldKit.cmd. Press H for Quick Checklist.txt; full guide is menu 11.\n'
        'Start with menu 1 (local check), then 2 (advisory preflight), then 4 (camera view).\n'
        'Menu 14 is the game-day check order. Menu 13 records each enabled run locally.\n'
                'Auto Routes.html shows every current auto on both alliances. Read Auto Routes.txt for starts.\n'
        'Menu 15 / ShotTuning.cmd provides five-minute offline RPM tuning and baseline restore.\n'
        'Camera must see mapped 3D tags. Measure robot CENTER/physical FRONT heading.\n'
        'Use 5 for tag stand-off, 6 for disabled captures, 7 for offline analysis.\n'
        'Distance prompts accept 24in, 6ft, 50cm or 2m; bare numbers mean METERS. Angles mean degrees.\n'
        'Results show error/jitter in cm/degrees and next checks, with full raw data saved locally.\n'
        'Only change mount when physical lens measurements support it (8 -> 9 -> 10).\n'
        'Guide and Python NT runtime are bundled; no hotspot/AI connection is needed.\n'
        'Robot-local Ethernet/Wi-Fi is still required for preflight/view/capture/deploy.\n'
        'Source checkout, sibling Catalyst library, installed JDK and Gradle cache must stay on this laptop.\n'
        'This is not a portable installer for a different computer.\n\n'
        'Local network: Systemcore 10.58.5.2; Limelight 10.58.5.13:5801.\n'
        'If unreachable, power camera and connect to robot LAN; laptop must be on 10.58.5.x/24,\n'
        'using an unused address (not .2, .11, .12 or .13). Wait for camera startup; do not reset it.\n'
        'Three Camera Shop.txt covers the planned left .12 / right .11 additions and offline setup previews.\n'
        'An Internet connection is irrelevant to the robot LAN. Do not update packages at the field.\n\n'
        'PRE-DEPLOY CHECK: fully-in sensor zero differs from the 7-inch park (2 inches out).\n'
        'Confirm its power-on reference. Agitation: halfway in, confirmed quarter-inch reset,\n'
        'then a faster finish to 7 inches, starting at 90% flywheel speed. Verify saved settings while disabled,\n'
        'then actual motion with Fuel. The kit does not change these values.\n'
        'Keep DS disabled while typing: Space is E-stop even when DS is unfocused.\n'
        'Stop captures/recorders before a match. Preflight never gates DS enable or field loading.\n'
        'Emergency shot: hold D-pad right, manual rear aim at 1.42m CENTER-to-HUB-center.\n'
        'Base 1350 RPM, hood table 12.5deg clamped to13deg; existing trims still apply.\n'
        'Force waits for speed/hood, ignores field pose, and stops on release.\n'
        'See Shot Investigation.txt for the confirmed faults and test limits.\n\n'
        f'Source: {ROOT}\nMeasurements: {ROOT / "recordings/field-calibration"}\n', encoding='utf-8')
    files = [ROOT/'tools/field_calibration.py', ROOT/'tools/field_kit.py', ROOT/'tools/shot_tuning.py', ROOT/'tools/deploy.py',
             ROOT/'tools/preflight.py', ROOT/'tools/record.py', ROOT/'tools/ds_topics.py',
             ROOT/'tools/camera_manifest.py', ROOT/'tools/multicamera_setup.py',
             ROOT/'src/main/java/frc/robot/Constants.java', ROOT/'docs/THREE_CAMERA_SHOP_2026-10-22.md',
             ROOT/'docs/GAMEDAY_2026-10-10.md', ROOT/'docs/FIVE_MINUTE_SHOT_TUNING.md', ROOT/'docs/SHOT_INVESTIGATION_2026-10-10.md', ROOT/'docs/FIELD_CALIBRATION.md', ROOT/'docs/FIELD_QUICKSTART.md', ROOT/'tools/field-assets/FRC2026_WELDED.fmap']
    manifest = {'robot_source': str(ROOT), 'robot_commit': git(ROOT, 'rev-parse', 'HEAD'),
                'source_dirty': bool(git(ROOT, 'status', '--porcelain', '--untracked-files=no')),
                'library_commit': git(ROOT.parent/'FrcCatalyst-alpha7', 'rev-parse', 'HEAD'),
                'python': sys.executable, 'pyntcore': '2026.2.2', 'devtools': devtools,
                'hashes': {str(p.relative_to(ROOT)): hashlib.sha256(p.read_bytes()).hexdigest() for p in files},
                'wheel_hashes': {p.name: hashlib.sha256(p.read_bytes()).hexdigest() for p in wheels.glob('*.whl')},
                'robot_deployed_by_preparation': False}
    (dest/'manifest.json').write_text(json.dumps(manifest, indent=2), encoding='utf-8')
    print(f'Prepared: {dest}\nNo robot connection or deployment was attempted.')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, subprocess.CalledProcessError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
