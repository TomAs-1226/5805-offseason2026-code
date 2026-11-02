#!/usr/bin/env python3
"""Bound Numbers' historical WPILib/Phoenix logs without touching active recordings.

Runs separately from the robot program. A cleanup failure cannot gate startup or enable.
The 2 GiB budget is a target: the latest 2 hours are never selected; open descriptors
are checked immediately before each deletion. Writers do not participate in an atomic lock.
"""
import argparse
from dataclasses import dataclass
import json
import os
from pathlib import Path
import re
import stat as stat_module
import time

ROOT = Path('/home/systemcore/logs')
GIB = 1024 ** 3
MAX_BYTES = 2 * GIB
MIN_FREE = GIB
# 24 h protected a whole event day: at CAMIS (2026-10-31) every log was recent, nothing could go,
# and the disk filled. Two hours still keeps the latest match until it is copied off.
RECENT_SECONDS = 2 * 60 * 60
MAX_AGE_SECONDS = 7 * 24 * 60 * 60
LOG_NAME = re.compile(
    r'(?:WPILIB_(?:\d{8}_\d{6}[^/]*|TBD_[^/]+)\.wpilog|'
    r'(?:can_s\d_)?\d{4}-\d{2}-\d{2}_\d{2}-\d{2}-\d{2}\.hoot)\Z')


@dataclass(frozen=True)
class LogFile:
    path: Path
    size: int
    mtime: float
    inode: int
    mtime_ns: int


def find_logs(root):
    """Never follow symlinks or include arbitrary files sharing the log directory."""
    if root.is_symlink() or not root.is_dir() or root.resolve() != root:
        raise ValueError('Log root must be a real, resolved directory')
    found = []
    for directory, folders, names in os.walk(root, followlinks=False):
        folders[:] = [n for n in folders if not (Path(directory) / n).is_symlink()]
        for name in names:
            path = Path(directory) / name
            if not LOG_NAME.fullmatch(name) or path.is_symlink() or not path.is_file():
                continue
            if path.resolve() != path or not path.is_relative_to(root):
                continue
            stat = path.stat()
            found.append(LogFile(path, stat.st_size, stat.st_mtime,
                                 stat.st_ino, stat.st_mtime_ns))
    return found


def open_files(proc_root=Path('/proc')):
    """Fail closed on inaccessible process descriptors; the service runs as root."""
    opened = set()
    for process in proc_root.iterdir():
        if not process.name.isdigit():
            continue
        try:
            for fd in (process / 'fd').iterdir():
                try:
                    opened.add(os.readlink(fd))
                except FileNotFoundError:
                    pass  # process/file closed during inspection
        except FileNotFoundError:
            pass  # process exited
    return opened


def plan_cleanup(files, opened, now, free_bytes):
    remaining = sum(f.size for f in files)
    candidates = []
    for item in sorted(files, key=lambda f: (f.mtime, str(f.path))):
        age = now - item.mtime
        if age < RECENT_SECONDS or str(item.path) in opened:
            continue
        if remaining > MAX_BYTES or free_bytes < MIN_FREE or age >= MAX_AGE_SECONDS:
            candidates.append(item)
            remaining -= item.size
            free_bytes += item.size
    return candidates


def unchanged(item, root, opened):
    p = item.path
    if p.is_symlink() or p.resolve() != p or not p.is_relative_to(root):
        return False
    if str(p) in opened or not LOG_NAME.fullmatch(p.name):
        return False
    try:
        stat = p.stat()
    except FileNotFoundError:
        return False
    return (stat.st_ino, stat.st_size, stat.st_mtime_ns) == (
        item.inode, item.size, item.mtime_ns)


def remove_candidate(item, root):
    """Unlink relative to no-follow directory descriptors, rechecking active files."""
    if not unchanged(item, root, set()):
        return False
    relative = item.path.relative_to(root)
    flags = os.O_RDONLY | os.O_DIRECTORY | os.O_NOFOLLOW
    descriptor = os.open(root, flags)
    try:
        for part in relative.parts[:-1]:
            next_descriptor = os.open(part, flags, dir_fd=descriptor)
            os.close(descriptor)
            descriptor = next_descriptor
        if str(item.path) in open_files():
            return False
        current = os.stat(relative.name, dir_fd=descriptor, follow_symlinks=False)
        if not stat_module.S_ISREG(current.st_mode):
            return False
        if (current.st_ino, current.st_size, current.st_mtime_ns) != (
                item.inode, item.size, item.mtime_ns):
            return False
        os.unlink(relative.name, dir_fd=descriptor)
        return True
    except (FileNotFoundError, NotADirectoryError):
        return False
    finally:
        os.close(descriptor)


def cleanup(root=ROOT, dry_run=False):
    files = find_logs(root)
    disk = os.statvfs(root)
    free = disk.f_bavail * disk.f_frsize
    selected = plan_cleanup(files, open_files(), time.time(), free)
    # Explicit counts precede all removals; inspect descriptors again before unlinking.
    result = {'dry_run': dry_run, 'log_files': len(files),
              'log_bytes_before': sum(f.size for f in files),
              'free_bytes_before': free, 'target_log_bytes': MAX_BYTES,
              'minimum_free_bytes': MIN_FREE, 'protect_recent_hours': RECENT_SECONDS / 3600,
              'candidate_count': len(selected), 'deleted_count': 0,
              'deleted_bytes': 0, 'candidate_paths': [str(f.path) for f in selected]}
    if not dry_run:
        for item in selected:
            if remove_candidate(item, root):
                result['deleted_count'] += 1
                result['deleted_bytes'] += item.size
    after = os.statvfs(root)
    result['free_bytes_after'] = after.f_bavail * after.f_frsize
    result['log_bytes_after'] = sum(f.size for f in find_logs(root))
    result['target_exceeded_by_protected_logs'] = result['log_bytes_after'] > MAX_BYTES
    return result


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dry-run', action='store_true')
    args = parser.parse_args()
    print(json.dumps(cleanup(dry_run=args.dry_run), sort_keys=True))
