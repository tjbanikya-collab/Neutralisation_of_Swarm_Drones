"""
Quick-look analysis of a trial's telemetry.csv.

Answers, per vehicle: did it spin, did it climb, did it move. Written to
investigate the "beyblading" report (F-3 in DECISIONS.md) but it doubles
as the standard per-trial health check.

Usage:
    python3 optimizer/analyze_telemetry.py runs/<trial>/telemetry.csv
"""

import sys

import numpy as np
import pandas as pd

# A multicopter holding heading drifts by well under this. Sustained yaw
# above it is the "beyblading" signature rather than normal manoeuvring.
SPIN_THRESHOLD = 0.5      # rad/s (~29 deg/s)


def main(path):
    df = pd.read_csv(path)
    if df.empty:
        print('telemetry.csv is empty -- recorder never received anything')
        return 1

    print(f'{len(df)} samples | {df.t.min():.1f}-{df.t.max():.1f} s | '
          f'{df.vehicle.nunique()} vehicles')

    # A system-clock step during a trial corrupts the time axis and every
    # rate derived from it. Refuse to report rather than quietly average
    # over it -- one run on 2026-09-14 jumped 19 hours mid-trial.
    if 'wall_jump' in df and df.wall_jump.max() > 0:
        print('\n*** SYSTEM CLOCK JUMPED DURING THIS TRIAL — DISCARD IT ***')
        print('    Wall-clock was stepped (NTP?). Re-run before using.\n')

    # PX4 fills x/y/z with arbitrary values when the estimate is invalid.
    # Treating those as measurements produced -47,529 m altitudes and
    # multi-kilometre "displacements" in earlier analysis. Filter, and say
    # how much was dropped -- the invalid fraction is itself a health
    # metric worth seeing.
    if 'xy_valid' in df:
        total = len(df)
        inv_xy = int((df.xy_valid == 0).sum())
        inv_z = int((df.z_valid == 0).sum())
        df = df[(df.xy_valid == 1) & (df.z_valid == 1)].copy()
        print(f'\nvalidity: dropped {total - len(df)} of {total} samples '
              f'({(total - len(df)) / max(total, 1) * 100:.1f}%) — '
              f'xy_invalid={inv_xy}, z_invalid={inv_z}')
        if df.empty:
            print('  every sample was invalid — the EKF never converged')
            return 1
    else:
        print('\n(!) telemetry has no validity columns — recorded before the '
              'flags were added. Numbers below may include invalid samples.')
    print()

    hdr = (f'{"vehicle":>12} {"|yaw rate| mean":>15} {"p95":>8} {"max":>8} '
           f'{"% spinning":>11} {"max alt":>9} {"net disp":>9} {"path":>8}')
    print(hdr)
    print('-' * len(hdr))

    for v, g in df.groupby('vehicle', sort=True):
        yr = pd.to_numeric(g.yaw_rate, errors='coerce').dropna().abs()
        if yr.empty:
            print(f'{v:>12}   (no yaw-rate samples)')
            continue

        spinning = float((yr > SPIN_THRESHOLD).mean() * 100.0)
        # PX4 NED: z is DOWN, so altitude above origin is -z.
        # CHANGE 2026-09-21: columns relabelled after they misled a reading.
        # "alt" was always the MAX altitude (an enemy's 30 m post-kill RTL
        # climb read as "flew at 30 m"), and "dist moved" was NET
        # start->end displacement (a round trip read as "never moved").
        # Path length added -- the distance actually flown.
        alt = float(-g.z.min())
        moved = float(np.hypot(g.x.iloc[-1] - g.x.iloc[0],
                               g.y.iloc[-1] - g.y.iloc[0]))
        path = float(np.hypot(np.diff(g.x.to_numpy()), np.diff(g.y.to_numpy())).sum())
        flag = '  <-- SPINNING' if spinning > 20.0 else ''
        print(f'{v:>12} {yr.mean():>15.3f} {yr.quantile(0.95):>8.3f} '
              f'{yr.max():>8.3f} {spinning:>10.1f}% {alt:>9.2f} '
              f'{moved:>9.2f} {path:>8.1f}{flag}')

    print()
    # Verdict is per-vehicle, not fleet-averaged. Averaging hides the case
    # that matters: one airframe spinning continuously while five sit
    # still reads as a calm fleet, which is exactly backwards.
    spinners = []
    for v, g in df.groupby('vehicle', sort=True):
        yr = pd.to_numeric(g.yaw_rate, errors='coerce').dropna().abs()
        if not yr.empty and float((yr > SPIN_THRESHOLD).mean()) > 0.20:
            spinners.append(v)
    if spinners:
        print(f'-> beyblading CONFIRMED (F-3) on: {", ".join(spinners)}')
    else:
        print('-> no vehicle spinning >20% of samples')

    # Aliasing guard. yaw_rate is a wrapped finite difference, so any true
    # rotation faster than pi/dt reads as exactly pi/dt. If many samples
    # sit at that ceiling the sample rate is too low and the magnitudes
    # below are floors, not measurements.
    all_yr = pd.to_numeric(df.yaw_rate, errors='coerce').dropna().abs()
    dt = float(df.t.diff().replace(0, np.nan).dropna().median())
    ceiling = np.pi / max(dt, 1e-9)
    clipped = int((all_yr >= 0.99 * ceiling).sum())
    print(f'   aliasing check: {clipped}/{len(all_yr)} samples at the '
          f'{ceiling:.1f} rad/s ceiling'
          + ('  <-- UNDERSAMPLED, magnitudes are floors' if clipped > 0.01 * len(all_yr)
             else '  (rates are real, not artifacts)'))

    # Cumulative rotation: distinguishes a vehicle spinning steadily in one
    # direction (a real spin) from one oscillating about a held heading.
    print()
    print('cumulative |rotation| over the run (revolutions):')
    for v, g in df.groupby('vehicle', sort=True):
        yr = pd.to_numeric(g.yaw_rate, errors='coerce').fillna(0.0)
        dt = g.t.diff().fillna(0.0)
        net = float((yr * dt).sum() / (2 * np.pi))
        total = float((yr.abs() * dt).sum() / (2 * np.pi))
        print(f'  {v:>10}: net {net:>8.2f} rev | total {total:>8.2f} rev')
    return 0


if __name__ == '__main__':
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(2)
    sys.exit(main(sys.argv[1]))
