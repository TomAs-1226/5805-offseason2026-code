#!/usr/bin/env python3
"""Offline camera measurements. Capture is read-only; set-mount edits local source only."""
import argparse
import cmath
import hashlib
import importlib.metadata
import json
import math
from pathlib import Path
import re
import statistics
import sys
import time

from ds_topics import valid_control_word

ROOT = Path(__file__).resolve().parent.parent
MAP = ROOT / 'tools' / 'field-assets' / 'FRC2026_WELDED.fmap'
OUT = ROOT / 'recordings' / 'field-calibration'
POSE_KEYS = ('botpose_wpiblue', 'botpose_orb_wpiblue')
CAMERA_KEYS = ('hb', 'tv', 'tid', 'getpipe', 'getpipetype', *POSE_KEYS,
              'rawfiducials', 'stddevs', 'camerapose_robotspace',
              'camerapose_robotspace_set', 'robot_orientation_set',
              'targetpose_cameraspace', 'camerapose_targetspace')
ROBOT_KEYS = ('/Catalyst/Swerve/Pose', '/Catalyst/Swerve/HeadingDeg',
              '/Catalyst/Swerve/OmegaRadPerSec', '/Catalyst/Vision/Seeded',
              '/Catalyst/Numbers/Localization/Level', '/Catalyst/Numbers/Localization/Why',
              '/Catalyst/Numbers/Localization/SecondsSinceFix',
              '/Catalyst/Numbers/Build/Commit', '/Catalyst/Numbers/Build/Dirty')


def finite_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def wrap(degrees):
    return (degrees + 180.0) % 360.0 - 180.0


def clean(value):
    if isinstance(value, bytes):
        return {'hex': value.hex()}
    if isinstance(value, float) and not math.isfinite(value):
        return str(value)
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    if isinstance(value, dict):
        return {k: clean(v) for k, v in value.items()}
    return value


def write_json(path, value):
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(clean(value), indent=2, allow_nan=False), encoding='utf-8')


def require_capture_disabled(raw):
    if not valid_control_word(raw):
        raise ValueError('Disabled state unknown. Connect Driver Station and keep it disabled.')
    word = int.from_bytes(raw, 'little')
    if word & (1 << 58):
        raise ValueError('Robot enabled: calibration capture stopped. Disable before measuring.')
    if word & (1 << 59):
        raise ValueError('E-stop reported: resolve it before collecting calibration measurements.')


def tag_point(map_data, tag_id, normal_m, left_m):
    """Cached Limelight fmap is CENTER-origin; return a known center in WPILib blue coordinates."""
    tags = [t for t in map_data['fiducials'] if t['id'] == tag_id]
    if len(tags) != 1:
        raise ValueError(f'Tag {tag_id} is not uniquely present in the map.')
    m = tags[0]['transform']
    if len(m) != 16 or not all(finite_number(v) for v in m):
        raise ValueError('Invalid tag transform.')
    if abs(m[8]) > 0.05 or abs(m[9]) > 0.05:
        raise ValueError('This helper requires an upright tag; inspect its transform manually.')
    yaw = math.atan2(m[4], m[0])
    x = m[3] + map_data['fieldlength'] / 2 + math.cos(yaw) * normal_m - math.sin(yaw) * left_m
    y = m[7] + map_data['fieldwidth'] / 2 + math.sin(yaw) * normal_m + math.cos(yaw) * left_m
    if not (0 <= x <= map_data['fieldlength'] and 0 <= y <= map_data['fieldwidth']):
        raise ValueError('Computed robot center is outside the field; check units and signs.')
    return {'x_m': x, 'y_m': y, 'tag_height_m': m[11],
            'rear_camera_facing_tag_robot_yaw_deg': wrap(math.degrees(yaw + math.atan2(left_m, normal_m)))}


def valid_pose(array):
    return (isinstance(array, (list, tuple)) and len(array) >= 11
            and all(finite_number(v) for v in array[:11]) and array[7] >= 1)


def sample_summary(rows, known):
    results = {}
    for key in POSE_KEYS:
        poses = [r[key] for r in rows if valid_pose(r.get(key))]
        if not poses:
            results[key] = {'samples': 0}
            continue
        ex = [p[0] - known['x_m'] for p in poses]
        ey = [p[1] - known['y_m'] for p in poses]
        yaw = [wrap(p[5] - known['yaw_deg']) for p in poses]
        mx, my = statistics.median(ex), statistics.median(ey)
        angle = math.degrees(cmath.phase(sum(cmath.rect(1, math.radians(v)) for v in yaw)))
        spread = math.sqrt(sum((x-mx)**2 + (y-my)**2 for x, y in zip(ex, ey)) / len(ex))
        results[key] = {'samples': len(poses), 'median_error_x_m': mx, 'median_error_y_m': my,
                        'median_xy_error_m': math.hypot(mx, my), 'xy_spread_rms_m': spread,
                        'yaw_error_deg': wrap(angle),
                        'yaw_spread_rms_deg': math.sqrt(sum(wrap(v-angle)**2 for v in yaw)/len(yaw))}
    return results


def within_quick_targets(summary):
    return (summary.get('samples', 0) >= 10 and summary['median_xy_error_m'] <= .10
            and abs(summary['yaw_error_deg']) <= 3 and summary['xy_spread_rms_m'] <= .05
            and summary['yaw_spread_rms_deg'] <= 3)


def print_pose_report(summary):
    print('Quick-check targets: XY error <=10 cm, yaw error <=3 deg, XY jitter <=5 cm, yaw jitter <=3 deg.')
    print('These are diagnostic targets, not certification of field accuracy or match readiness.')
    for key, name in zip(POSE_KEYS, ('MT1 (independent tag heading)', 'MT2 (uses gyro heading)')):
        s = summary.get(key, {})
        if not s.get('samples'):
            print(f'{name}: NO FRESH VALID POSES. Check 3D tag visibility/map/output and retry.')
            continue
        print(f'{name}: {s["samples"]} samples; XY error {s["median_xy_error_m"]*100:.1f} cm '
              f'(X {s["median_error_x_m"]*100:+.1f}, Y {s["median_error_y_m"]*100:+.1f}); '
              f'yaw error {s["yaw_error_deg"]:+.1f} deg.')
        print(f'  Jitter: XY {s["xy_spread_rms_m"]*100:.1f} cm; yaw {s["yaw_spread_rms_deg"]:.1f} deg. '
              + ('Within quick-check targets.' if within_quick_targets(s) else 'INVESTIGATE before accepting this measurement.'))
        if s.get('samples', 0) < 10 or s['xy_spread_rms_m'] > .05 or s['yaw_spread_rms_deg'] > 3:
            print('  Hold still, improve tag view/lighting and repeat; do not tune a mount from unstable data.')
    mt1, mt2 = (summary.get(k, {}) for k in POSE_KEYS)
    if within_quick_targets(mt1) and mt2.get('samples', 0) >= 10 and not within_quick_targets(mt2):
        print('MT1 fits but MT2 does not: check robot heading/yaw feed before changing the camera mount.')
    elif mt1.get('samples', 0) >= 10 and not within_quick_targets(mt1):
        print('Recheck measured center/physical heading, mapped tag and lens mount. A single pose cannot identify the cause.')


def diagnose(records):
    signatures = set()
    missing_mount = False
    for rec in records:
        camera = rec.get('camera')
        mount_keys = (f'/Catalyst/Vision/{camera}/RobotToCamera',
                      f'/{camera}/camerapose_robotspace_set', f'/{camera}/camerapose_robotspace')
        if not rec.get('rows'):
            missing_mount = True
        for row in rec.get('rows', []):
            mounts = [row.get('topics', {}).get(k, {}).get('value') for k in mount_keys]
            if any(not isinstance(m, (list, tuple)) or len(m) != 6 or not all(finite_number(v) for v in m) for m in mounts):
                missing_mount = True
            signatures.add((rec.get('map_sha256'), rec.get('robot'), camera, rec.get('session'), json.dumps(mounts)))
    if missing_mount:
        return {'note': 'Canonical mount, sent override or camera mount readback was not recorded. Individual pose errors remain available; no offset fitted.'}
    if len(signatures) > 1:
        return {'note': 'Captures use different maps, robots, cameras, sessions or mounts (including within a capture). Analyze one unchanged setup at a time; no offset fitted.'}
    usable = []
    for rec in records:
        s = rec['summary'].get('botpose_wpiblue', {})
        if (s.get('samples', 0) < 10 or abs(s.get('yaw_error_deg', 180)) > 3
                or s.get('yaw_spread_rms_deg', 180) > 3 or s.get('xy_spread_rms_m', 1) > .05):
            continue
        usable.append((rec['known'], s))
    if len(usable) < 3:
        return {'note': 'Need >=3 stable MT1 captures with independently measured heading within 3 deg. No offset fitted.'}
    r = [cmath.rect(1, math.radians(k['yaw_deg'])) for k, _ in usable]
    e = [complex(s['median_error_x_m'], s['median_error_y_m']) for _, s in usable]
    mr, me = sum(r)/len(r), sum(e)/len(e)
    denominator = sum(abs(v-mr)**2 for v in r)
    if denominator < .25 * len(r):
        return {'note': 'Headings are too similar to distinguish field bias from mount translation. No offset fitted.'}
    body = sum((v-mr).conjugate()*(err-me) for v, err in zip(r, e))/denominator
    bias = me-mr*body
    residual = math.sqrt(sum(abs(err-(bias+v*body))**2 for v, err in zip(r, e))/len(r))
    return {'note': 'Diagnostic planar model ONLY, not a full camera calibration or an automatic correction.',
            'captures': len(r), 'body_frame_error_x_m': body.real, 'body_frame_error_y_m': body.imag,
            'field_frame_bias_x_m': bias.real, 'field_frame_bias_y_m': bias.imag,
            'residual_rms_m': residual,
            'interpretation': 'Rotating error can be mount-related; fixed field bias can be map/tag/measurement-related. '
                              'Verify physically at additional tags and distances; yaw, pitch and lens errors can imitate both.'}


def capture(args):
    import ntcore
    inst = ntcore.NetworkTableInstance.create()
    inst.startClient4('numbers-field-calibration-readonly')
    inst.setServer(args.robot, ntcore.NetworkTableInstance.kDefaultPort4)
    cam = '/' + args.camera + '/'
    prefixes = [cam+k for k in CAMERA_KEYS] + list(ROBOT_KEYS)
    prefixes += ['/DriverStation/ControlWord', '/FMSInfo/ControlWord',
                 f'/Catalyst/Vision/{args.camera}/RobotToCamera']
    keep = ntcore.MultiSubscriber(inst, prefixes, ntcore.PubSubOptions(periodic=.02, sendAll=True, keepDuplicates=True))
    keys = [cam+k for k in CAMERA_KEYS] + list(ROBOT_KEYS) + [f'/Catalyst/Vision/{args.camera}/RobotToCamera']
    keys += ['/DriverStation/ControlWord', '/FMSInfo/ControlWord']
    entries = {k: inst.getEntry(k) for k in keys}
    record = {'kind': 'numbers-camera-calibration', 'schema': 1,
              'known': {'x_m': args.x, 'y_m': args.y, 'yaw_deg': args.yaw},
              'label': args.label, 'robot': args.robot, 'camera': args.camera,
              'session': args.session,
              'coordinate_frame': 'WPILib BLUE origin on BOTH alliances',
              'map_sha256': hashlib.sha256(MAP.read_bytes()).hexdigest(),
              'rows': [], 'complete': False, 'note': 'NT topics are asynchronous; each value keeps its own timestamps.'}
    filename = OUT / time.strftime('%Y-%m-%d') / args.session / (time.strftime('%H%M%S') + f'-{time.time_ns()%1000000:06d}.json')
    try:
        deadline = time.monotonic()+6
        while not inst.isConnected() and time.monotonic() < deadline:
            time.sleep(.05)
        if not inst.isConnected():
            raise ValueError(f'No robot NT connection at {args.robot}:5810. Check tether and laptop subnet.')
        time.sleep(.5)
        seen_hb = seen_pose = None
        end = time.monotonic()+args.seconds
        while time.monotonic() < end:
            if not inst.isConnected():
                raise ValueError('Robot connection lost; incomplete capture saved.')
            native = entries['/DriverStation/ControlWord']
            cw = native if native.exists() else entries['/FMSInfo/ControlWord']
            value = cw.getValue()
            require_capture_disabled(value.value() if value.isValid() else None)
            values = {k: e.getValue() for k, e in entries.items()}
            raw = {k: v.value() if v.isValid() else None for k, v in values.items()}
            hb, pose = raw[cam+'hb'], raw[cam+'botpose_wpiblue']
            pose_time = values[cam+'botpose_wpiblue'].time()
            now = ntcore._now()
            fresh = (0 <= now-pose_time <= 400000 and values[cam+'hb'].isValid()
                     and 0 <= now-values[cam+'hb'].time() <= 400000)
            if (raw[cam+'tv'] == 1 and finite_number(hb) and hb != seen_hb
                    and pose_time != seen_pose and valid_pose(pose) and fresh):
                row = {'botpose_wpiblue': list(pose),
                       'botpose_orb_wpiblue': raw[cam+'botpose_orb_wpiblue'],
                       'local_time_us': now,
                       'topics': {k: {'value': raw[k], 'time_us': v.time(), 'server_time_us': v.server_time()}
                                  for k, v in values.items() if v.isValid()}}
                # MT2 may arrive separately; only include a fresh MT2 pose in the summary.
                mt2 = values[cam+'botpose_orb_wpiblue']
                if not mt2.isValid() or not (0 <= now-mt2.time() <= 400000):
                    row['botpose_orb_wpiblue'] = None
                record['rows'].append(row)
                seen_hb, seen_pose = hb, pose_time
            time.sleep(.02)
        if len(record['rows']) < 10:
            raise ValueError('Fewer than 10 fresh MT1 poses. Check tag visibility, 3D pipeline and field map; retry.')
        record['complete'] = True
    except (ValueError, KeyboardInterrupt) as exc:
        record['error'] = str(exc) or 'Interrupted by operator'
    finally:
        record['summary'] = sample_summary(record['rows'], record['known'])
        write_json(filename, record)
        inst.stopClient()
        del keep
        ntcore.NetworkTableInstance.destroy(inst)
    if not record['complete']:
        print('INCOMPLETE CAPTURE: do not accept it as a calibration measurement.')
    print_pose_report(record['summary'])
    print(f'Saved: {filename}')
    if not record['complete']:
        raise ValueError(record.get('error', 'Incomplete capture'))


MOUNT_PATTERN = re.compile(r'(new Camera\("limelight-shooter",\s*"[^"]+",\s*from581\()([^()]+)(\)\))')


def mount_edit(text, canonical):
    limits = [(-1.5, 1.5), (-1.5, 1.5), (.05, 2.0), (-90, 90), (-90, 90), (-180, 180)]
    if len(canonical) != 6 or any(not finite_number(v) or not lo <= v <= hi
                                   for v, (lo, hi) in zip(canonical, limits)):
        raise ValueError('Invalid measured mount: use meters XYZ and NWU degrees roll/pitch/yaw within limits.')
    x, y, z, roll, pitch, yaw = canonical
    old_order = [x/.0254, -y/.0254, z/.0254, -pitch, yaw, roll]
    replacement = ', '.join(format(v, '.12g') for v in old_order)
    result, count = MOUNT_PATTERN.subn(lambda m: m[1]+replacement+m[3], text)
    if count != 1:
        raise ValueError('Expected exactly one shooter mount tuple. Source changed; no file was edited.')
    return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    sub = ap.add_subparsers(dest='command', required=True)
    sub.add_parser('doctor', help='Check local runtime, cached map and source paths; no robot calls')
    p = sub.add_parser('tag', help='Convert cached centered-map tag measurements to blue-origin robot center')
    p.add_argument('--id', type=int, required=True)
    p.add_argument('--normal', type=float, required=True, help='meters out from tag FRONT plane to robot CENTER')
    p.add_argument('--left', type=float, default=0, help='meters along tag local +Y (left when facing outward)')
    p = sub.add_parser('capture', help='Read-only stationary DISABLED capture; never writes NT')
    for name in ('x', 'y', 'yaw'):
        p.add_argument('--'+name, type=float, required=True)
    p.add_argument('--label', default='known-spot')
    p.add_argument('--session', default='field-check', help='Unchanged field/setup name: letters, digits, underscore or dash, max 40 characters')
    p.add_argument('--robot', default='10.58.5.2')
    p.add_argument('--camera', default='limelight-shooter')
    p.add_argument('--seconds', type=float, default=5)
    p = sub.add_parser('analyze', help='Summarize previously saved measurements without a robot connection')
    p.add_argument('directory', nargs='?', type=Path, default=OUT/time.strftime('%Y-%m-%d'))
    p = sub.add_parser('set-mount', help='Edit ONLY local shooter mount source; requires rebuild/deploy to take effect')
    for name in ('x', 'y', 'z', 'roll', 'pitch', 'yaw'):
        p.add_argument('--'+name, type=float, required=True)
    p.add_argument('--apply', action='store_true', help='Actually write local source; otherwise preview only')
    args = ap.parse_args()
    if args.command == 'doctor':
        import ntcore
        print(f'Python: {sys.executable}\npyntcore: {importlib.metadata.version("pyntcore")}')
        print(f'Robot source: {ROOT}\nCached map: {MAP}\nSaved captures: {OUT}')
        data = json.loads(MAP.read_text(encoding='utf-8'))
        print(f'Map contains {len(data["fiducials"])} tags; frame conversion: centered fmap -> blue origin.')
        print('Local checks complete. No robot/network connection was attempted.')
    elif args.command == 'tag':
        if not finite_number(args.normal) or args.normal <= 0 or not finite_number(args.left):
            raise ValueError('Use positive normal distance in meters and finite lateral distance.')
        print(json.dumps(tag_point(json.loads(MAP.read_text(encoding='utf-8')), args.id, args.normal, args.left), indent=2))
    elif args.command == 'capture':
        if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,39}', args.session):
            raise ValueError('Session must contain 1..40 letters/digits/underscores/dashes; no path characters.')
        if (not all(finite_number(v) for v in (args.x, args.y, args.yaw, args.seconds))
                or not 0 <= args.x <= 16.541 or not 0 <= args.y <= 8.069
                or not -180 <= args.yaw <= 180 or not 1 <= args.seconds <= 30):
            raise ValueError('Check blue-origin position, yaw [-180,180] degrees and capture duration 1..30 seconds.')
        capture(args)
    elif args.command == 'analyze':
        records = []
        for f in sorted(args.directory.rglob('*.json')):
            rec = json.loads(f.read_text(encoding='utf-8'))
            if rec.get('kind') == 'numbers-camera-calibration' and rec.get('complete'):
                records.append(rec)
                print(f'\n{f.name} {rec["label"]}:')
                print_pose_report(rec['summary'])
        report = {'complete_captures': len(records), 'diagnostic': diagnose(records)}
        print(json.dumps(report, indent=2))
        write_json(args.directory/'analysis.json', report)
    else:
        path = ROOT/'src/main/java/frc/robot/Constants.java'
        canonical = [args.x, args.y, args.z, args.roll, args.pitch, args.yaw]
        text = path.read_bytes().decode('utf-8')
        edited = mount_edit(text, canonical)
        print('Canonical mount [X forward,Y left,Z up,roll,pitch,yaw]:', canonical)
        print('Updated source tuple:', MOUNT_PATTERN.search(edited)[2])
        if args.apply:
            path.write_bytes(edited.encode('utf-8'))
            write_json(OUT/'measured-mount.json', {'canonical': canonical, 'source': str(path), 'deployed': False})
            print('Local source updated. Run OFFLINE BUILD, then GUARDED DEPLOY while disabled. Not yet on robot.')
        else:
            print('Preview only. Add --apply after checking your physical lens measurements.')


if __name__ == '__main__':
    try:
        main()
    except (ValueError, ImportError, OSError) as exc:
        print(f'ERROR: {exc}', file=sys.stderr)
        sys.exit(1)
