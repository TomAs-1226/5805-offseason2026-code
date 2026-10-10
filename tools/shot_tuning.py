#!/usr/bin/env python3
"""Offline practice assistant: disabled-only tuning writes; read-only volley recording."""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics
import struct
import time
from ds_topics import driver_station_value, valid_control_word
from field_kit import distance_m

ROOT = Path(__file__).resolve().parent.parent
SHOT = '/Catalyst/Numbers/Shooter/'
MANUAL = SHOT+'ManualScoreRpm'
TRIMS = {SHOT+'RpmTrim': 1., SHOT+'NearRpmTrim': 1., SHOT+'FarRpmTrim': 1.,
         SHOT+'FeedRpmTrim': 1., SHOT+'HoodOffsetDeg': 0.}
HUBS = {'blue': (4.6255, 4.0346), 'red': (11.9155, 4.0346)}
KEYS = ['/Catalyst/RobotManager/'+k for k in ('CommandedRpm', 'ScoringBaselineRpm',
        'ScoringDistanceMeters', 'ShotSpeedErrorRpm', 'State', 'BlockedBy')]
KEYS += ['/Catalyst/Hood/GoalAngle',
         '/Catalyst/Numbers/Localization/ScoringUsable', '/Catalyst/Vision/Seeded',
         '/Catalyst/Swerve/Pose', '/limelight-shooter/botpose_wpiblue',
         '/limelight-shooter/botpose_orb_wpiblue', '/limelight-shooter/tv', '/limelight-shooter/hb']


def hub_range(pose, alliance):
    if not isinstance(pose, (list, tuple)) or len(pose) < 11 or pose[7] < 1:
        return None
    if not all(isinstance(x, (int, float)) and math.isfinite(x) for x in pose[:11]):
        return None
    return math.hypot(pose[0]-HUBS[alliance][0], pose[1]-HUBS[alliance][1])


def require_writable(raw):
    if not valid_control_word(raw):
        raise ValueError('Disabled state unknown; connect DS first.')
    word = int.from_bytes(raw, 'little')
    if word & ((1 << 58) | (1 << 59) | (1 << 60)):
        raise ValueError('Disable first; no tuning writes while enabled, e-stopped or attached to FMS.')
    if not word & (1 << 61):
        raise ValueError('Connect Driver Station in Teleop and keep it disabled before tuning.')
    if (word >> 56) & 3 != 2:
        raise ValueError('Select Teleop mode for practice tuning; autonomous clears manual RPM.')


def bounded_rpm(text):
    rpm = float(text)
    if not math.isfinite(rpm) or rpm != 0 and not 800 <= rpm <= 3000:
        raise ValueError('Use 0 for table baseline, or 800..3000 RPM.')
    return rpm


def validate_baseline(values):
    if set(values) != set(TRIMS):
        raise ValueError('Baseline must contain exactly the five shot settings.')
    for key, value in values.items():
        lo, hi = (-5., 5.) if key.endswith('HoodOffsetDeg') else (.7, 1.6 if key.endswith('FeedRpmTrim') else 1.4)
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError('Invalid baseline setting '+key)


def wait_saved(read, guard, expected, timeout=4., now=time.monotonic, sleep=time.sleep):
    """Allow the robot's disabled-only writer to observe, debounce and finish its atomic save."""
    began = now()
    status = '/Catalyst/Numbers/Tuning/'
    while now()-began < timeout:
        guard()
        error = read(status+'Error')
        if isinstance(error, str) and error:
            raise ValueError('Robot tuning save failed: '+error)
        if (now()-began >= .8 and read(status+'SavePending') is False
                and read(status+'SavedFile') is True and error == ''
                and all(read(key) == value for key, value in expected.items())):
            return True
        sleep(.05)
    raise ValueError('Save not confirmed. Keep disabled and connected; do not reboot until SavePending=false and Error is empty.')


def main():
    import ntcore
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--robot', default='10.58.5.2')
    ap.add_argument('--baseline', type=Path, default=ROOT/'recordings/shot-tuning/baseline.json')
    args = ap.parse_args()
    inst = ntcore.NetworkTableInstance.create()
    inst.startClient4('numbers-offline-shot-tuner')
    inst.setServer(args.robot)
    keep = ntcore.MultiSubscriber(inst, [''], ntcore.PubSubOptions(periodic=.05))
    def read(key):
        value = inst.getEntry(key).getValue()
        return value.value() if value.isValid() else None
    def control():
        return driver_station_value(read, 'ControlWord')
    def guard():
        if not inst.isConnected():
            raise ValueError('Robot disconnected; no tuning write.')
        require_writable(control())
    def write(key, value):
        guard()
        if not inst.getEntry(key).exists():
            raise ValueError('Robot does not declare '+key+'; deploy the prepared build first.')
        if not inst.getEntry(key).setDouble(value):
            raise ValueError('Robot rejected the numeric entry '+key)
        inst.flush()
        time.sleep(.05)
    deadline = time.monotonic()+6
    while not inst.isConnected() and time.monotonic()<deadline:
        time.sleep(.1)
    if not inst.isConnected():
        raise ValueError('No robot; connect to its LAN, not the Internet.')
    time.sleep(.8)
    override_changed = False
    try:
        wait_end = time.monotonic()+45
        last_reason = None
        while True:
            try:
                point = None
                guard()
                break
            except ValueError as exc:
                reason = str(exc)
                if reason != last_reason:
                    print('READ ONLY:', reason)
                    print('Open Driver Station, select Teleop, leave DISABLED. Waiting up to45seconds; no robot values changed.')
                    last_reason = reason
                if time.monotonic() >= wait_end:
                    print('Not ready for edits. Reopen this tuner after connecting DS. Baseline unchanged.')
                    return 0
                time.sleep(.2)
        if not inst.getEntry(MANUAL).exists():
            print('New RPM control is not deployed yet. Baseline unchanged; reopen after deployment.')
            return 0
        if not args.baseline.exists():
            args.baseline.parent.mkdir(parents=True, exist_ok=True)
            values = {k: read(k) for k in TRIMS}
            validate_baseline(values)
            args.baseline.write_text(json.dumps(values, indent=2), encoding='utf-8')
        baseline = json.loads(args.baseline.read_text(encoding='utf-8'))
        validate_baseline(baseline)
        alliance = input('Practice hub alliance [red/blue]: ').strip().lower()
        if alliance not in HUBS:
            raise ValueError('Choose red or blue; field poses always use Blue coordinates.')
        measured = None
        while True:
            guard()  # No typing on this laptop while DS is enabled.
            snapshot = {k: read(k) for k in KEYS}
            table = snapshot[KEYS[2]]
            print('\nBASELINE RPM:', snapshot[KEYS[1]], 'MANUAL:', read(MANUAL),
                  'TABLE RANGE m:', table, 'BLOCKER:', snapshot[KEYS[5]])
            # These are raw camera poses, never average tag distance or camera-to-tag range.
            for pose_key in KEYS[-4:-2]:
                fresh = snapshot['/limelight-shooter/tv'] == 1 and all(
                    inst.getEntry(key).getValue().isValid() and
                    0 <= ntcore._now()-inst.getEntry(key).getValue().time() <= 400000
                    for key in (pose_key, '/limelight-shooter/hb'))
                r = hub_range(snapshot[pose_key], alliance) if fresh else None
                label = pose_key.rsplit('/', 1)[-1]
                print(label, 'center-to-hub:', 'NO TAG POSE' if r is None else f'{r:.3f}m / {r/.0254:.1f}in')
                if r is not None and measured is not None:
                    print(f'  Camera minus tape: {(r-measured)/.0254:+.1f}in')
            pose = snapshot['/Catalyst/Swerve/Pose']
            if isinstance(pose, (bytes, bytearray)) and len(pose) == 24:
                x, y, _ = struct.unpack('<3d', pose)
                r = math.hypot(x-HUBS[alliance][0], y-HUBS[alliance][1])
                print(f'Fused robot center-to-hub: {r:.3f}m / {r/.0254:.1f}in; seeded={snapshot["/Catalyst/Vision/Seeded"]}')
            print('1 Set RPM   2 Test 3 balls / record range   3 Table mode   4 Save successful endpoint RPM')
            print('5 Restore original baseline   0 Exit (manual RPM off)')
            command = input('Choose, or type an RPM directly: ').strip().lower().split()
            if not command:
                continue
            try:
                if command == ['1']:
                    command = ['rpm', input('Shooter RPM (800..3000; 0=table): ').strip()]
                elif command == ['2']:
                    text = input('Robot CENTER to HUB CENTER, inches [Enter=keep previous]: ').strip()
                    if text:
                        measured = distance_m(text+'in' if text.replace('.', '', 1).isdigit() else text)
                        if not measured > 0:
                            raise ValueError('Distance must be positive.')
                    command = ['v']
                elif command == ['3']:
                    command = ['off']
                elif command == ['4']:
                    manual = read(MANUAL)
                    if measured is None or not isinstance(manual, (int, float)) or manual <= 0:
                        raise ValueError('Test a known distance with manual RPM first.')
                    endpoint, table = ('near', 1350.) if abs(measured-1.42) <= .10 else ('far', 1900.) if abs(measured-4.92) <= .10 else (None, None)
                    if endpoint is None:
                        raise ValueError('Endpoint save requires55.9in close or193.7in far (within4in). At intermediate range, keep recorded results for fitting.')
                    global_trim = read(SHOT+'RpmTrim')
                    if not isinstance(global_trim, (int, float)) or not .7 <= global_trim <= 1.4:
                        raise ValueError('Invalid global trim.')
                    command = [endpoint, str(manual/(table*global_trim))]
                    point = {'time': time.time(), 'tape_m': measured, 'alliance': alliance,
                             'manual_rpm': manual, 'endpoint': endpoint, 'trim': float(command[1]),
                             'global_trim': global_trim, 'hood_offset_deg': read(SHOT+'HoodOffsetDeg'),
                             'robot_table_range_m': read('/Catalyst/RobotManager/ScoringDistanceMeters'),
                             'robot_commit': read('/Catalyst/Numbers/Build/Commit')}
                    print(f'Saving {endpoint} trim {float(command[1]):.4f} from {manual:.0f}RPM. Other endpoint unchanged.')
                elif command == ['5']:
                    command = ['restore']
                elif command == ['0']:
                    command = ['q']
                elif len(command) == 1 and command[0].replace('.', '', 1).isdigit():
                    command = ['rpm', command[0]]
                if command[0] in ('q', 'off', 'restore'):
                    write(MANUAL, 0.)
                    override_changed = False
                    if command[0] == 'restore':
                        for key, value in baseline.items():
                            write(key, value)
                        wait_saved(read, guard, baseline)
                        print('SAVED TO ROBOT: original baseline restored; manual RPM off. Reboot-safe.')
                    if command[0] == 'q':
                        return 0
                elif command[0] == 'd':
                    measured = distance_m(' '.join(command[1:]))
                    if not measured > 0:
                        raise ValueError('Tape distance must be positive.')
                elif command[0] == 'rpm' and len(command) == 2:
                    rpm = bounded_rpm(command[1])
                    override_changed = override_changed or rpm > 0
                    write(MANUAL, rpm)
                    override_changed = rpm > 0
                    time.sleep(.15)
                    print(f'Live RPM request: {rpm:.0f}. Robot manual-mode acknowledgement: '+str(read('/Catalyst/RobotManager/ManualScoreRpmActive')))
                elif command[0] in ('near', 'far') and len(command) == 2:
                    trim = float(command[1])
                    if not math.isfinite(trim) or not .7 <= trim <= 1.4:
                        raise ValueError('Trim must be .7..1.4; adjust by .02 initially.')
                    key = SHOT+command[0].title()+'RpmTrim'
                    write(key, trim)
                    write(MANUAL, 0.)
                    override_changed = False
                    wait_saved(read, guard, {key: trim})
                    if point is not None:
                        point['robot_save_confirmed'] = True
                        point = {k: None if isinstance(v, float) and not math.isfinite(v) else v for k, v in point.items()}
                        folder = ROOT/'recordings/shot-tuning'
                        folder.mkdir(parents=True, exist_ok=True)
                        with (folder/'saved-points.jsonl').open('a', encoding='utf-8') as file:
                            file.write(json.dumps(point, allow_nan=False)+'\n')
                    print('SAVED TO ROBOT: table mode active for AUTO + SOTF; manual RPM off. Reboot-safe.')
                elif command == ['v']:
                    folder = ROOT/'recordings/shot-tuning'
                    folder.mkdir(parents=True, exist_ok=True)
                    path = folder/time.strftime('volley-%Y%m%d-%H%M%S.csv')
                    rows, started = [], False
                    end = time.monotonic()+180
                    print('READ-ONLY NOW. Enable teleop, hold RT for 3 balls, release, DISABLE. Do not type while enabled.')
                    with path.open('w', newline='', encoding='utf-8') as file:
                        csvout = csv.writer(file)
                        csvout.writerow(['time', 'tape_m', 'alliance', *KEYS])
                        while time.monotonic()<end:
                            if not inst.isConnected():
                                raise ValueError('Robot disconnected; partial volley saved.')
                            raw = control()
                            if not valid_control_word(raw):
                                raise ValueError('DS state lost; partial volley saved.')
                            enabled = bool(int.from_bytes(raw, 'little') & (1 << 58))
                            if started and not enabled:
                                break
                            started |= enabled
                            row = {k: read(k) for k in KEYS}
                            csvout.writerow([time.time(), measured, alliance,
                                             *[json.dumps(row[k], default=lambda x: bytes(x).hex()) for k in KEYS]])
                            if enabled and row[KEYS[4]] in ('SCORE', 'FORCE_SCORE', 'FALLBACK_SCORE'):
                                rows.append(row)
                            time.sleep(.05)
                    guard()
                    print('Saved', path)
                    errors = [r[KEYS[3]] for r in rows if isinstance(r[KEYS[3]], (float, int)) and math.isfinite(r[KEYS[3]])]
                    if errors:
                        print(f'Loaded RPM error: median {statistics.median(errors):+.0f}, min {min(errors):+.0f}, max {max(errors):+.0f}')
                    ranges = [r[KEYS[2]] for r in rows if isinstance(r[KEYS[2]], (float, int)) and math.isfinite(r[KEYS[2]])]
                    if ranges:
                        print(f'Volley table range: {statistics.median(ranges):.3f}m / {statistics.median(ranges)/.0254:.1f}in')
                    outcome = input('Result [high/short/made/aim/feed] + notes: ').strip()
                    path.with_suffix('.json').write_text(json.dumps({'tape_m': measured, 'alliance': alliance,
                        'manual_rpm': read(MANUAL), 'trims': {k: read(k) for k in TRIMS}, 'outcome': outcome}, indent=2), encoding='utf-8')
                else:
                    print('Use one of the commands shown.')
            except (ValueError, IndexError) as exc:
                print('ERROR:', exc)
    finally:
        # Attempt to end practice override, but never write if robot is enabled/disconnected.
        if override_changed:
            try:
                write(MANUAL, 0.)
                time.sleep(.15)
            except ValueError:
                print('A practice RPM override remains: disable and set ManualScoreRpm=0 in Console before match.')
        inst.stopClient()


if __name__ == '__main__':
    try:
        main()
    except (ValueError, OSError, KeyboardInterrupt) as exc:
        raise SystemExit(str(exc) or 'Stopped; check ManualScoreRpm=0 before match.')
