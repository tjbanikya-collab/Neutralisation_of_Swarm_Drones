# For every search trial: at the first tick with horizontal commands (mission
# release), does any drone get a velocity that differs from the shared lead
# velocity by > 2 m/s (i.e. it was assigned another drone's slot)?
import csv, glob, json, collections, statistics as S, sys
res = collections.defaultdict(lambda: [0, 0, 0, 0])   # trials, swapped, patrol_contact, patrol_contact&swapped
for n in (3, 4, 5, 6, 8):
    for d in glob.glob(f'runs/campaigns/opt/n{n}/*/*/a*'):
        sp = d + '/setpoints.csv'; tr = d + '/trial_result.json'
        try:
            r = json.load(open(tr))
        except Exception:
            continue
        if r.get('status') not in ('OK', 'FLIGHT_FAIL'):
            continue
        ticks = collections.defaultdict(dict)
        with open(sp) as fh:
            for row in csv.DictReader(fh):
                if row['vehicle'] == f'px4_{n}':
                    continue
                vx, vy = float(row['vx']), float(row['vy'])
                ticks[round(float(row['wall']), 1)][row['vehicle']] = (vx, vy)
        first = None
        for t in sorted(ticks):
            v = ticks[t]
            if len(v) == n and all(abs(a) + abs(b) > 1.0 for a, b in v.values()):
                first = v; break
        if not first:
            continue
        mx = S.median(a for a, _ in first.values()); my = S.median(b for _, b in first.values())
        swapped = any(((a - mx) ** 2 + (b - my) ** 2) ** 0.5 > 2.0 for a, b in first.values())
        pc = any(e.get('phase') == 'patrol' for e in r.get('contacts') or [])
        x = res[n]; x[0] += 1; x[1] += swapped; x[2] += pc; x[3] += pc and swapped
for n, (t, s, p, ps) in sorted(res.items()):
    print(f'N={n}: trials {t}, wrong slot at release {s} ({100*s/t:.0f}%), patrol contacts {p}, of which with wrong slot {ps}')
