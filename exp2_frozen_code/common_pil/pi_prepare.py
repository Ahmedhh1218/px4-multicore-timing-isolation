"""Run on Pi: materialize pinned build dependencies without touching old source.

The caller first clones the clean base into a new task-local directory. This
helper reuses local Git objects for five required submodules and checks every
gitlink commit. It never erases, resets or edits an existing source checkout.
"""
import argparse
import json
from pathlib import Path
import subprocess

BASE = 'd6f12ad1c4f70ad3230afd7d86e971421e02fef4'
MODULES = ('src/modules/mavlink/mavlink', 'src/drivers/gps/devices',
           'src/lib/events/libevents', 'src/lib/heatshrink/heatshrink',
           'src/modules/mavlink/mavlink/pymavlink')


def git(path, *args):
    return subprocess.check_output(['git', '-C', str(path), *args], text=True).strip()


def prepare(source, target):
    source, target = source.resolve(), target.resolve()
    allowed = (Path.home() / 'px4-build').resolve()
    if target == source or target == allowed or allowed not in target.parents:
        raise ValueError('new source must be a task-local directory under ~/px4-build')
    if git(target, 'rev-parse', 'HEAD') != BASE or git(target, 'status', '--porcelain'):
        raise ValueError('target must be the clean pinned base before patching')
    identities = {}
    for module in MODULES:
        # Nested pymavlink's gitlink belongs to MAVLink, not PX4's root.
        parent = target
        relative = module
        if module.endswith('/pymavlink'):
            parent = target / 'src/modules/mavlink/mavlink'
            relative = 'pymavlink'
        row = git(parent, 'ls-tree', 'HEAD', relative).split()
        if len(row) < 4 or row[:2] != ['160000', 'commit']:
            raise ValueError('missing gitlink: ' + module)
        expected = row[2]
        src, dest = source / module, target / module
        if not (src / '.git').exists():
            raise ValueError('original dependency absent: ' + module)
        if (dest / '.git').exists():
            raise ValueError('refusing to replace preexisting dependency: ' + module)
        subprocess.run(['git', 'clone', '--shared', '--no-hardlinks', '--no-checkout',
                        str(src), str(dest)], check=True)
        subprocess.run(['git', '-C', str(dest), 'checkout', '--detach', expected], check=True)
        if git(dest, 'rev-parse', 'HEAD') != expected:
            raise ValueError('dependency identity mismatch: ' + module)
        identities[module] = expected
    if git(target, 'status', '--porcelain'):
        raise ValueError('clean base changed during dependency preparation')
    return {'base_commit': BASE, 'base_checkout_clean': True, 'submodules': identities}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--target', type=Path, required=True)
    args = parser.parse_args()
    print(json.dumps(prepare(args.source, args.target), sort_keys=True))


if __name__ == '__main__':
    main()
