#!/usr/bin/env python3
"""Local operator menu. No robot connection occurs until the operator chooses a network action."""
import argparse
import os
from pathlib import Path
import math
import re
import shutil
import subprocess
import sys
import time
import webbrowser

ROOT = Path(__file__).resolve().parent.parent


def run(args):
    print('\nRunning:', subprocess.list2cmdline([str(x) for x in args]))
    result = subprocess.run([str(x) for x in args], cwd=ROOT)
    print('Completed successfully.' if result.returncode == 0 else f'Failed (exit {result.returncode}); read the output above.')
    return result.returncode


def distance_m(text):
    match = re.fullmatch(r'([+-]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][+-]?\d+)?)\s*(m|cm|mm|in|ft)?', text.strip().lower())
    if not match:
        raise ValueError('Use a distance such as 2m, 24in, 6ft or 50cm. Bare numbers mean meters.')
    value = float(match[1]) * {None: 1, 'm': 1, 'cm': .01, 'mm': .001, 'in': .0254, 'ft': .3048}[match[2]]
    if not math.isfinite(value):
        raise ValueError('Distance must be finite.')
    return value


def number(label, *, distance=False):
    text = input(label+(' (bare = m; in/ft/cm/mm accepted)' if distance else '')+': ').strip()
    value = distance_m(text) if distance else float(text)
    if not math.isfinite(value):
        raise ValueError('Measurement must be finite.')
    return value


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--self-test', action='store_true', help='Validate local prerequisites without robot/network access')
    ap.add_argument('--kit-root', type=Path)
    args = ap.parse_args()
    devtools = shutil.which('devtools') or shutil.which('devtools.cmd')
    calib = ROOT/'tools/field_calibration.py'
    doc = ROOT/'docs/FIELD_CALIBRATION.md'
    display_doc = args.kit_root/'Field Calibration.txt' if args.kit_root else doc
    quick_doc = args.kit_root/'Quick Checklist.txt' if args.kit_root else ROOT/'docs/FIELD_QUICKSTART.md'
    session = 'field-check'
    if args.self_test:
        if not devtools or not calib.exists() or not doc.exists():
            raise ValueError('Missing devtools, field tool or guide. Use the prepared Windows laptop checkout.')
        return run([sys.executable, calib, 'doctor'])
    while True:
        print('\nNUMBERS FIELD KIT - local robot network; internet not required')
        print('Keep Driver Station DISABLED while typing. Capture never enables or actuates anything.')
        print('1 Local kit check    2 Advisory preflight    3 Open Console    4 Open camera web UI')
        print('5 Tag stand-off calculator    6 Capture known pose    7 Analyze captures')
        print('8 Enter measured camera mount    9 Offline build    10 Guarded offline deploy')
        print('11 Open field guide    12 Open saved measurements    13 Record enabled runs')
        print('14 Game-day checks    15 Five-minute shot tuning    H Quick checklist    0 Exit')
        choice = input('Choose: ').strip()
        try:
            if choice == '0':
                return 0
            if choice == '1':
                run([sys.executable, calib, 'doctor'])
            elif choice == '2':
                run([sys.executable, ROOT/'tools/preflight.py', '--camera', '10.58.5.11'])
            elif choice == '3':
                link = Path.home()/'Desktop/Catalyst Console.lnk'
                if not link.exists():
                    raise ValueError('Use the installed Catalyst Console Start Menu shortcut.')
                os.startfile(link)
            elif choice == '4':
                webbrowser.open('http://10.58.5.11:5801')
            elif choice == '5':
                tag = int(input('Tag ID: '))
                normal = number('Distance outward from tag FRONT plane to ROBOT CENTER (not bumper)', distance=True)
                left = number('Distance along tag local +Y (0 if centered)', distance=True)
                run([sys.executable, calib, 'tag', f'--id={tag}', f'--normal={normal}', f'--left={left}'])
            elif choice == '6':
                print('Measure robot CENTER in BLUE-origin coordinates on either alliance.')
                x, y = number('X distance', distance=True), number('Y distance', distance=True)
                yaw = number('Physical robot FRONT heading deg (+X=0, CCW positive)')
                label = input('Spot/tag/session label: ').strip() or 'known-spot'
                session = input(f'Unchanged field/setup session name [{session}]: ').strip() or session
                if input('Robot disabled and stationary at that measured spot? Type YES: ').strip() == 'YES':
                    run([sys.executable, calib, 'capture', f'--x={x}', f'--y={y}', f'--yaw={yaw}', f'--label={label}', f'--session={session}'])
            elif choice == '7':
                folder = input(f'Capture folder (Enter = today/{session}; separate sessions for different setups): ').strip()
                default = ROOT/'recordings/field-calibration'/time.strftime('%Y-%m-%d')/session
                run([sys.executable, calib, 'analyze', folder or default])
            elif choice == '8':
                print('PHYSICALLY MEASURE lens pose. This edits local source; no change reaches the robot yet.')
                print('Meters X forward,Y LEFT,Z up; degrees roll,pitch NWU,yaw. Tilt UP means NEGATIVE pitch.')
                values = [number(name, distance=i < 3) for i, name in enumerate(('X meters', 'Y meters', 'Z meters', 'roll deg', 'pitch deg', 'yaw deg'))]
                cmd = [sys.executable, calib, 'set-mount']
                for key, value in zip(('x', 'y', 'z', 'roll', 'pitch', 'yaw'), values):
                    cmd += [f'--{key}={value}']
                if run(cmd) == 0 and input('These are measured values. Type APPLY to edit only shooter mount: ').strip() == 'APPLY':
                    run(cmd+['--apply'])
            elif choice == '9':
                if not devtools:
                    raise ValueError('devtools missing from PATH. Open a normal terminal or see kit guide.')
                run([devtools, 'gradle', '--', '--offline', 'jar', 'installDist', 'buildSystemcoreRelease'])
            elif choice == '10':
                print('Deploy restarts the program. Confirm intake power-on reference before its next motion.')
                if input('Robot is disabled; build passed. Type DEPLOY: ').strip() == 'DEPLOY':
                    run([sys.executable, ROOT/'tools/deploy.py', '--offline'])
            elif choice == '11':
                os.startfile(display_doc if display_doc.exists() else doc)
            elif choice == '12':
                folder = ROOT/'recordings/field-calibration'
                folder.mkdir(parents=True, exist_ok=True)
                os.startfile(folder)
            elif choice == '13':
                print('Read-only recorder. Start while disabled; it saves one CSV per enabled run.')
                print('It keeps running through disable. Stop with Ctrl-C only AFTER disabling.')
                print('Leave this laptop unattended while enabled; DS treats Space as E-stop.')
                run([sys.executable, ROOT/'tools/record.py', '--no-report'])
            elif choice == '14':
                guide = args.kit_root/'Game Day Checks.txt' if args.kit_root else ROOT/'docs/GAMEDAY_2026-10-10.md'
                os.startfile(guide)
            elif choice == '15':
                cmd = [sys.executable, ROOT/'tools/shot_tuning.py']
                if args.kit_root:
                    cmd += ['--baseline', args.kit_root/'Shot Baseline.json']
                run(cmd)
            elif choice.lower() == 'h':
                os.startfile(quick_doc)
            else:
                print('Choose one of the numbered actions, H for the checklist, or 0 to exit.')
        except (ValueError, OSError) as exc:
            print('ERROR:', exc)


if __name__ == '__main__':
    try:
        sys.exit(main())
    except (ValueError, KeyboardInterrupt) as exc:
        print(str(exc) or 'Stopped by operator')
        sys.exit(1)
