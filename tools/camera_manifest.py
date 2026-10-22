"""Camera identities and mounts from the robot source; importing never contacts hardware."""
from pathlib import Path
import re

ROOT = Path(__file__).resolve().parent.parent
SOURCE = ROOT / 'src/main/java/frc/robot/Constants.java'
PATTERN = re.compile(r'new Camera\("(limelight-[^"]+)",\s*"([^"]+)",\s*from581\(([^)]+)\)\)')


def cameras(source=None):
    entries = []
    for name, address, values in PATTERN.findall(SOURCE.read_text(encoding='utf-8') if source is None else source):
        forward, right, up, pitch, yaw, roll = map(float, values.split(','))
        entries.append(dict(role=name.removeprefix('limelight-'), name=name, address=address,
                            stream_url=f'http://{address}:5800/',
                            mount_classic_fru=[forward*.0254, right*.0254, up*.0254, roll, pitch, yaw],
                            mount_canonical_nwu=[forward*.0254, -right*.0254, up*.0254, roll, -pitch, yaw]))
    if len(entries) != 3 or len({c['name'] for c in entries}) != 3 or len({c['address'] for c in entries}) != 3:
        raise ValueError('Expected three unique camera names and addresses in Constants.Vision.')
    return entries
