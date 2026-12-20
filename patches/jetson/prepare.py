"""Verify the original files and the Jetson overlay. Never writes to a running installation."""
import argparse
import hashlib
import json
from pathlib import Path
import shutil

OVERLAY = Path(__file__).resolve().parent
ORIGINAL = OVERLAY.parents[1] / 'robot_originals'


def sources():
    originals = json.loads((ORIGINAL / 'source-manifest.json').read_text())
    patch = json.loads((OVERLAY / 'manifest.json').read_text())
    if originals['captured_date'] != patch['base']:
        raise ValueError('Overlay and original capture dates disagree')
    files = {}
    for root, rows in ((ORIGINAL, originals['files']), (OVERLAY, patch['files'])):
        for row in rows:
            name = Path(row['path'])
            if name.is_absolute() or '..' in name.parts:
                raise ValueError(f'Invalid source path: {name}')
            if root == OVERLAY and row['baseline'] != (files[name][1] if name in files else None):
                raise ValueError(f'Unexpected original for {name}')
            path = root / name
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            if digest != row['sha256']:
                raise ValueError(f'Source checksum mismatch: {name}')
            files[name] = (path, digest)
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='Create a new directory for offline review')
    target = parser.parse_args().output
    files = sources()
    print(f'Verified {len(files)} files in the combined source tree.')
    if target is None:
        return
    target.mkdir()  # Refuse existing destinations, including the actual robot home.
    for name, (source, _) in files.items():
        dest = target / name
        dest.parent.mkdir(parents=True, exist_ok=True)
        shutil.copy2(source, dest)
        if dest.suffix == '.sh':
            dest.chmod(dest.stat().st_mode | 0o100)
    print(f'Prepared sources in {target}. No device installation or service startup.')


if __name__ == '__main__':
    main()
