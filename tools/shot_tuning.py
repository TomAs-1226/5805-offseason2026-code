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
SCORE_TRIM = SHOT+'ScoreRpmTrim'
SCORE_OFFSET = SHOT+'ScoreRpmOffset'
TRIMS = {SHOT+'RpmTrim': 1., SHOT+'NearRpmTrim': 1., SHOT+'FarRpmTrim': 1.,
         SHOT+'FeedRpmTrim': 1., SHOT+'HoodOffsetDeg': 0., SCORE_TRIM: 1., SCORE_OFFSET: -5.}
POINT_KEYS = [SHOT+name+str(i) for i in range(4) for name in ('TunedDistanceMeters', 'TunedRpm')]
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


def point_updates(distance, target_rpm, read):
    """Store a successful measured target before trims, so the robot applies them only once."""
    if not isinstance(distance, (int, float)) or not math.isfinite(distance) or not 1 <= distance <= 6:
        raise ValueError('Measured center-to-hub distance must be 39.4..236.2 inches (1..6m).')
    if type(target_rpm) not in (int, float) or not math.isfinite(target_rpm):
        raise ValueError('No finite successful scoring RPM is available to save.')
    bounded_rpm(target_rpm)
    if target_rpm == 0:
        raise ValueError('No successful scoring RPM is available to save.')
    trims = [read(SHOT+k) for k in ('RpmTrim', 'NearRpmTrim', 'FarRpmTrim', 'ScoreRpmTrim')]
    if any(type(v) not in (int, float) or not math.isfinite(v) or not .7 <= v <= 1.4 for v in trims):
        raise ValueError('Invalid scoring trim; original settings preserved.')
    weight = min(1., max(0., (distance-1.42)/(4.92-1.42)))
    offset = read(SCORE_OFFSET)
    if type(offset) not in (int, float) or not math.isfinite(offset) or not -100 <= offset <= 100:
        raise ValueError('Scoring offset missing or invalid; deploy the prepared build first.')
    base_rpm = (target_rpm-offset)/(trims[0]*(trims[1]*(1-weight)+trims[2]*weight)*trims[3])
    if not 800 <= base_rpm <= 3000:
        raise ValueError('Base point RPM is outside800..3000; check current trims.')
    slots = [(read(POINT_KEYS[2*i]), read(POINT_KEYS[2*i+1])) for i in range(4)]
    if any(type(v) not in (int, float) or not math.isfinite(v) for pair in slots for v in pair):
        raise ValueError('Measured-point controls missing; deploy the prepared build first.')
    slot = next((i for i, (d, r) in enumerate(slots) if abs(d-distance) <= .02), None)
    if slot is None:
        slot = next((i for i, (d, r) in enumerate(slots) if not (1 <= d <= 6 and 800 <= r <= 3000)), None)
    if slot is None:
        raise ValueError('All four measured points are saved. Retest an existing distance to update it.')
    return {POINT_KEYS[2*slot+1]: base_rpm, POINT_KEYS[2*slot]: distance}


def log_point(point):
    point = {k: None if isinstance(v, float) and not math.isfinite(v) else v for k, v in point.items()}
    folder = ROOT/'recordings/shot-tuning'
    folder.mkdir(parents=True, exist_ok=True)
    with (folder/'saved-points.jsonl').open('a', encoding='utf-8') as file:
        file.write(json.dumps(point, allow_nan=False)+'\n')


def successful_scoring_rpm(rows):
    targets = [row[KEYS[0]] for row in rows
               if row.get(KEYS[4]) in ('SCORE', 'FALLBACK_SCORE')
               and type(row.get(KEYS[0])) in (int, float)
               and math.isfinite(row[KEYS[0]]) and 800 <= row[KEYS[0]] <= 3000]
    return statistics.median(targets) if targets else None


def require_alliance(alliance, read):
    red = driver_station_value(read, 'IsRedAlliance')
    if type(red) is not bool or red != (alliance == 'red'):
        raise ValueError('Tuner hub and Driver Station alliance differ. Disable and reopen with the DS alliance.')


def validate_baseline(values):
    required = set(TRIMS)-{SCORE_TRIM, SCORE_OFFSET}
    if not required <= set(values) <= set(TRIMS):
        raise ValueError('Baseline must contain the declared shot settings.')
    for key, value in values.items():
        lo, hi = ((-100., 100.) if key == SCORE_OFFSET else (-5., 5.)
                  if key.endswith('HoodOffsetDeg') else (.7, 1.6 if key.endswith('FeedRpmTrim') else 1.4))
        if type(value) not in (int, float) or not math.isfinite(value) or not lo <= value <= hi:
            raise ValueError('Invalid baseline setting '+key)


def restored_baseline(values):
    validate_baseline(values)
    # Old baseline files predate both score-only adjustments; restore their original implicit values.
    return {SCORE_TRIM: 1., SCORE_OFFSET: 0., **values}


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
        if not inst.getEntry(MANUAL).exists() or not inst.getEntry(SCORE_TRIM).exists():
            print('New RPM control is not deployed yet. Baseline unchanged; reopen after deployment.')
            return 0
        if not args.baseline.exists():
            args.baseline.parent.mkdir(parents=True, exist_ok=True)
            values = {k: read(k) for k in TRIMS}
            validate_baseline(values)
            args.baseline.write_text(json.dumps(values, indent=2), encoding='utf-8')
        baseline = json.loads(args.baseline.read_text(encoding='utf-8'))
        validate_baseline(baseline)
        baseline = restored_baseline(baseline)
        alliance = input('Practice hub alliance [red/blue]: ').strip().lower()
        if alliance not in HUBS:
            raise ValueError('Choose red or blue; field poses always use Blue coordinates.')
        measured = None
        successful_volley = None
        while True:
            point = None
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
            print('1 Set RPM   2 Test 3 balls / record range   3 Table mode   4 Save successful measured RPM')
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
                        successful_volley = None
                    command = ['v']
                elif command == ['3']:
                    command = ['off']
                elif command == ['4']:
                    require_alliance(alliance, read)
                    if successful_volley is None or successful_volley[0] != measured:
                        raise ValueError('Test this measured distance with 2 and mark it made before saving.')
                    if successful_volley[2] != {k: read(k) for k in TRIMS}:
                        raise ValueError('Shot settings changed since the successful volley; retest before saving.')
                    target = successful_volley[1]
                    updates = point_updates(measured, target, read)
                    point = {'time': time.time(), 'tape_m': measured, 'alliance': alliance,
                             'successful_rpm': target, 'stored_values': updates,
                             'trims': {k: read(k) for k in TRIMS},
                             'robot_table_range_m': read('/Catalyst/RobotManager/ScoringDistanceMeters'),
                             'robot_commit': read('/Catalyst/Numbers/Build/Commit')}
                    for key, value in updates.items():
                        write(key, value)
                    write(MANUAL, 0.)
                    override_changed = False
                    wait_saved(read, guard, {**updates, MANUAL: 0.})
                    print(f'SAVED TO ROBOT: {measured/.0254:.1f}in, {target:.0f}RPM. AUTO + SOTF table; reboot-safe.')
                    point['robot_save_confirmed'] = True
                    try:
                        log_point(point)
                    except OSError as exc:
                        print('Robot save succeeded; local point journal could not be written:', exc)
                    continue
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
                        successful_volley = None
                        restored = {**baseline, **{key: 0. for key in POINT_KEYS if read(key) is not None}}
                        for key, value in restored.items():
                            write(key, value)
                        wait_saved(read, guard, {**restored, MANUAL: 0.})
                        print('SAVED TO ROBOT: original baseline restored; manual RPM off. Reboot-safe.')
                    if command[0] == 'q':
                        return 0
                elif command[0] == 'd':
                    measured = distance_m(' '.join(command[1:]))
                    successful_volley = None
                    if not measured > 0:
                        raise ValueError('Tape distance must be positive.')
                elif command[0] == 'rpm' and len(command) == 2:
                    successful_volley = None
                    rpm = bounded_rpm(command[1])
                    override_changed = override_changed or rpm > 0
                    write(MANUAL, rpm)
                    override_changed = rpm > 0
                    time.sleep(.15)
                    print(f'Live RPM request: {rpm:.0f}. Robot manual-mode acknowledgement: '+str(read('/Catalyst/RobotManager/ManualScoreRpmActive')))
                elif command[0] in ('near', 'far', 'score') and len(command) == 2:
                    successful_volley = None
                    trim = float(command[1])
                    if not math.isfinite(trim) or not .7 <= trim <= 1.4:
                        raise ValueError('Trim must be .7..1.4; adjust by .02 initially.')
                    key = SHOT+command[0].title()+'RpmTrim'
                    write(key, trim)
                    write(MANUAL, 0.)
                    override_changed = False
                    wait_saved(read, guard, {key: trim})
                    print('SAVED TO ROBOT: table mode active for AUTO + SOTF; manual RPM off. Reboot-safe.')
                elif command == ['v']:
                    require_alliance(alliance, read)
                    volley_trims = {k: read(k) for k in TRIMS}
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
                    target = successful_scoring_rpm(rows)
                    successful_volley = (measured, target, volley_trims) if target is not None and outcome.lower().split()[:1] == ['made'] else None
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
