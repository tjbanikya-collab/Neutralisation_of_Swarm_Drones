"""
Audit px4_msgs against the PX4 source tree for wire-type compatibility.

Run this BEFORE subscribing to any PX4 topic the code doesn't already
use. A mismatched message is not a loud failure: the DDS types simply
never match, the subscription sits there forever, and the callback is
never called. Nothing logs an error.

That cost a full 180 s trial on 2026-09-14 (F-6). A VehicleStatus
subscription was added to confirm arming; px4_msgs and PX4 v1.17 disagree
on that message's fields, so the callback never fired, every vehicle was
considered permanently unarmed, and the arm-retry ran forever.

CONSTANTS vs FIELDS is the distinction that matters. Two definitions can
differ in their constants (`uint8 FOO = 3`) and still be perfectly
wire-compatible, because constants aren't serialised. Only differing
FIELD declarations break the type. This script reports both, separately.

Usage:
    python3 optimizer/check_msg_compat.py                 # summary
    python3 optimizer/check_msg_compat.py VehicleStatus   # detail for one
    python3 optimizer/check_msg_compat.py --used          # only what the code uses
"""

import os
import sys

PX4_DIR = os.path.expanduser('~/PX4-Autopilot')
MSGS_DIR = os.path.expanduser('~/uav_ws/src/px4_msgs/msg')

# Messages the swarm/enemy nodes actually depend on.
USED = ['OffboardControlMode', 'TrajectorySetpoint', 'VehicleCommand',
        'VehicleLocalPosition']


def _src_dirs():
    """PX4 keeps versioned messages in msg/versioned and the rest in msg/.

    Both must be searched: OffboardControlMode lives in msg/ while
    VehicleStatus lives in msg/versioned, and checking only one silently
    reports the other as "missing" -- which reads like a problem when it
    isn't, and hides a real mismatch when it is.
    """
    dirs = []
    versioned = os.path.join(PX4_DIR, 'msg', 'versioned')
    if os.path.isdir(versioned):
        dirs.append(versioned)
    dirs.append(os.path.join(PX4_DIR, 'msg'))
    return dirs


def _find(name):
    for d in _src_dirs():
        p = os.path.join(d, f'{name}.msg')
        if os.path.exists(p):
            return p
    return None


def _lines(path, fields_only):
    out = []
    with open(path) as fh:
        for line in fh:
            line = line.split('#')[0].strip()
            if not line:
                continue
            if fields_only and '=' in line:
                continue        # constant, not serialised
            out.append(' '.join(line.split()))
    return out


def compare(name):
    """Returns (status, field_diff, const_differs). status in ok/FIELDS/missing."""
    a = _find(name)
    b = os.path.join(MSGS_DIR, f'{name}.msg')
    if a is None or not os.path.exists(b):
        return 'missing', [], False

    fa, fb = _lines(a, True), _lines(b, True)
    ca, cb = _lines(a, False), _lines(b, False)

    diff = []
    if fa != fb:
        only_px4 = [x for x in fa if x not in fb]
        only_msgs = [x for x in fb if x not in fa]
        diff = [('PX4 only', only_px4), ('px4_msgs only', only_msgs)]

    return ('ok' if fa == fb else 'FIELDS'), diff, (ca != cb)


def main(argv):
    names = sorted({f[:-4] for d in _src_dirs() if os.path.isdir(d)
                    for f in os.listdir(d) if f.endswith('.msg')})

    if argv and not argv[0].startswith('-'):
        name = argv[0]
        status, diff, const = compare(name)
        print(f'{name}: {status}'
              f'{"  (constants also differ)" if const else ""}')
        for label, items in diff:
            for it in items:
                print(f'   {label}: {it}')
        return 0 if status == 'ok' else 1

    if '--used' in argv:
        names = USED

    bad, const_only = [], []
    for n in names:
        status, _, const = compare(n)
        if status == 'FIELDS':
            bad.append(n)
        elif const:
            const_only.append(n)

    print(f'PX4 : {", ".join(_src_dirs())}')
    print(f'msgs: {MSGS_DIR}')
    print(f'\nchecked {len(names)} messages')
    print(f'  wire-compatible          : {len(names) - len(bad)}')
    print(f'  FIELD MISMATCH (unusable): {len(bad)}')
    print(f'  constants differ only (safe): {len(const_only)}')

    if bad:
        print('\nDo NOT subscribe to these -- the callback will never fire:')
        for n in bad:
            print(f'  {n}')
    if const_only:
        print('\nSafe to use (constants differ, but constants are not '
              'serialised -- check any numeric constant you rely on):')
        for n in const_only:
            print(f'  {n}')

    print('\nMessages this project depends on:')
    for n in USED:
        status, _, const = compare(n)
        tag = {'ok': 'OK', 'FIELDS': 'BROKEN', 'missing': 'MISSING'}[status]
        note = ' (constants differ)' if const and status == 'ok' else ''
        print(f'  {n:<28} {tag}{note}')

    return 1 if bad else 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
