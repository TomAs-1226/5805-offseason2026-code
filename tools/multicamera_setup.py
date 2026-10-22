#!/usr/bin/env python3
"""Prepare/inspect LL4s; camera writes require explicit --apply and fresh disabled DS evidence.

Default `plan` is offline. Hostnames/static IPs are assigned in Hardware Manager after physical
identification. This tool never changes OS, lens calibration, hostname, IP or robot orientation.
"""
import argparse
import hashlib
import importlib.metadata
import json
from pathlib import Path
import time
import urllib.request
from camera_manifest import ROOT, cameras
from ds_topics import driver_station_value, valid_control_word

FIELD_MAP = ROOT / 'tools/field-assets/FRC2026_WELDED.fmap'
FIELD_MAP_SHA = '5a2b0ce9069cf0e52602939121aa1f0bf3cdc5bc9adf8744eeebaf67350effbe'
OUT = ROOT / 'recordings/camera-setup'


def request(camera, route, data=None):
    req = urllib.request.Request(f"http://{camera['address']}:5807/{route}",
                                 data=None if data is None else json.dumps(data).encode(),
                                 headers={'Content-Type': 'application/json'},
                                 method='GET' if data is None else 'POST')
    with urllib.request.urlopen(req, timeout=4) as response:
        body = response.read().decode('utf-8')
        result = json.loads(body) if body.strip() else None
        if data is not None and (result is False or isinstance(result, dict) and result.get('success') is False):
            raise ValueError('Camera reported a rejected configuration request; inspect before retrying.')
        return result


def inspect(camera, pipeline):
    status = request(camera, 'status')
    if not isinstance(status, dict) or status.get('name') != camera['name']:
        raise ValueError(f"Camera identity mismatch: expected {camera['name']}; inspect Hardware Manager first.")
    if status.get('pipelineIndex') != pipeline:
        raise ValueError('Active pipeline differs from selected pipeline; inspect before editing.')
    profile = request(camera, f'pipeline-atindex?index={pipeline}')
    if not isinstance(profile, dict):
        raise ValueError('Pipeline API did not return a settings object; use the camera UI for this OS.')
    return dict(camera=camera, status=status, pipeline_index=pipeline, pipeline=profile,
                hardware=request(camera, 'hwreport'))


def require_disabled(raw, age, connected):
    if not connected or not valid_control_word(raw) or not 0 <= age <= 1:
        raise ValueError('Fresh connected Driver Station disabled state required; no camera write.')
    word = int.from_bytes(raw, 'little')
    if word & ((1 << 58) | (1 << 59) | (1 << 60)) or not word & (1 << 61):
        raise ValueError('Keep Driver Station attached and disabled, outside FMS; no camera write.')


def control_age_seconds(now_us, timestamp_us):
    # The pinned Python 2026 client uses MICROseconds, even against the alpha7 robot's nanosecond API.
    return (now_us-timestamp_us)/1_000_000


class DisabledGuard:
    def __init__(self, robot):
        import ntcore
        if not importlib.metadata.version('pyntcore').startswith('2026.'):
            raise ValueError('Use the field kit pyntcore 2026 client; verify timestamp units before another version can write.')
        self.ntcore = ntcore
        self.inst = ntcore.NetworkTableInstance.create()
        self.keep = ntcore.MultiSubscriber(self.inst, ['/DriverStation/', '/FMSInfo/'],
                                          ntcore.PubSubOptions(sendAll=True))
        self.inst.startClient4('numbers-camera-setup')
        self.inst.setServer(robot)
        deadline = time.monotonic()+6
        while time.monotonic() < deadline and not self.inst.isConnected():
            time.sleep(.1)
        time.sleep(.3)
        self.check()

    def check(self):
        def sample(key):
            value = self.inst.getEntry(key).getValue()
            return value if value.isValid() else None
        frame = driver_station_value(sample, 'ControlWord')
        age = float('inf') if frame is None else control_age_seconds(self.ntcore._now(), frame.time())
        require_disabled(None if frame is None else frame.value(), age, self.inst.isConnected())

    def close(self):
        self.keep.close()
        self.inst.stopClient()


def validate_patch(patch, profile):
    if not isinstance(patch, dict) or not patch:
        raise ValueError('Supply a nonempty partial pipeline JSON object.')
    # Use actual API fields from the inspected pipeline, never guess version-specific setting names.
    if any(key not in profile for key in patch):
        raise ValueError('Patch has a field absent from this camera pipeline; inspect its API schema.')
    if any(any(part in key.lower() for part in ('camera', 'calib', 'robot', 'pose', 'map', 'imu', 'transform'))
           for key in patch):
        raise ValueError('Mount, calibration, map and IMU fields require their dedicated workflow.')
    if any(type(value) != type(profile[key]) for key, value in patch.items()):
        raise ValueError('Patch field type differs from the inspected settings.')
    json.dumps(patch, allow_nan=False)
    return patch


def verified_fieldmap(path=FIELD_MAP):
    raw = path.read_bytes()
    if hashlib.sha256(raw).hexdigest() != FIELD_MAP_SHA:
        raise ValueError('Bundled welded fmap changed; do not restore an unknown or practice-modified map.')
    return json.loads(raw)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('action', choices=['plan', 'inspect', 'pipeline', 'restore-fieldmap'], nargs='?', default='plan')
    parser.add_argument('--camera', choices=['shooter', 'left', 'right'])
    parser.add_argument('--pipeline', type=int, choices=range(10), default=0)
    parser.add_argument('--robot', default='10.58.5.2')
    parser.add_argument('--patch', type=Path, help='Partial JSON settings from an inspected pipeline')
    parser.add_argument('--apply', action='store_true', help='Explicitly authorize the selected camera write')
    args = parser.parse_args(argv)
    plan = cameras()
    if args.action == 'plan':
        print(json.dumps(dict(cameras=plan, side_addresses='planned; verify physical identities at shop',
                              mount_status='same as 581 per Thomas; known-pose/spin verification pending'), indent=2))
        return 0
    if not args.camera:
        parser.error('--camera is required for hardware access')
    camera = next(c for c in plan if c['role'] == args.camera)
    operation = dict(action=args.action, camera=camera, pipeline=args.pipeline)
    if args.action == 'pipeline':
        if not args.patch:
            parser.error('pipeline requires --patch')
        operation['patch'] = json.loads(args.patch.read_text(encoding='utf-8'))
    if args.action == 'restore-fieldmap':
        verified_fieldmap()
        operation['fieldmap_sha256'] = FIELD_MAP_SHA
    if args.action != 'inspect' and not args.apply:
        print(json.dumps(dict(dry_run=True, operation=operation), indent=2, allow_nan=False))
        return 0  # No HTTP or NT connections in a dry run.
    guard = DisabledGuard(args.robot) if args.action != 'inspect' else None
    try:
        before = inspect(camera, args.pipeline)
        OUT.mkdir(parents=True, exist_ok=True)
        backup = OUT / f"{time.time_ns()}-{args.camera}-before.json"
        backup.write_text(json.dumps(before, indent=2, allow_nan=False), encoding='utf-8')
        if args.action == 'inspect':
            print(f'Read-only camera snapshot: {backup}')
            return 0
        if args.action == 'pipeline':
            patch = validate_patch(operation['patch'], before['pipeline'])
            guard.check()
            request(camera, 'update-pipeline?flush=1', patch)
            after = inspect(camera, args.pipeline)
            if any(after['pipeline'].get(k) != v for k, v in patch.items()):
                raise ValueError('Pipeline readback mismatch; settings require operator inspection.')
            print(f'Partial pipeline update read back; original snapshot: {backup}')
        else:
            guard.check()
            response = request(camera, 'upload-fieldmap', verified_fieldmap())
            after = inspect(camera, args.pipeline)
            after['fieldmap_upload_response'] = response
            after['fieldmap_sha256_sent'] = FIELD_MAP_SHA
            print('Welded map sent. HTTP acceptance is not map/geometry readback; verify in camera UI and known poses.')
        backup.with_name(backup.name.replace('-before', '-after')).write_text(
            json.dumps(after, indent=2, allow_nan=False), encoding='utf-8')
        return 0
    finally:
        if guard is not None:
            guard.close()


if __name__ == '__main__':
    try:
        raise SystemExit(main())
    except (ValueError, OSError) as exc:
        raise SystemExit(str(exc))
