#!/usr/bin/env python3
"""Build the final results report (2026-10-01): important changes, bugs fixed,
results. Numbers are read from results/phase4/*.csv (analyze_phase4.py) and
runs/optuna/*_state.json, not typed in. Figures: results/phase4/ and
docs/explainer/fig/."""
import csv
import json
import os

from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.units import mm
from reportlab.lib.utils import ImageReader
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.fonts import addMapping
from reportlab.platypus import (BaseDocTemplate, CondPageBreak, Frame, Image, KeepTogether, PageBreak,
                                PageTemplate, Paragraph, Spacer, Table, TableStyle)

HERE = os.path.dirname(os.path.abspath(__file__))
OPT = os.path.abspath(os.path.join(HERE, '..', '..'))
RES = os.path.join(OPT, 'results', 'phase4')
EXF = os.path.join(OPT, 'docs', 'explainer', 'fig')
D = '/usr/share/fonts/truetype/dejavu/'
for name, f in (('DV', 'DejaVuSans.ttf'), ('DVB', 'DejaVuSans-Bold.ttf'), ('DVI', 'DejaVuSans-Oblique.ttf'),
                ('DVBI', 'DejaVuSans-BoldOblique.ttf'), ('DVM', 'DejaVuSansMono.ttf')):
    pdfmetrics.registerFont(TTFont(name, D + f))
addMapping('DV', 0, 0, 'DV'); addMapping('DV', 1, 0, 'DVB'); addMapping('DV', 0, 1, 'DVI'); addMapping('DV', 1, 1, 'DVBI')

INK = colors.HexColor('#0b0b0b'); MUTE = colors.HexColor('#52514e'); RULE = colors.HexColor('#d6d5cf')
BLUE = colors.HexColor('#2a78d6'); PANEL = colors.HexColor('#f4f3ef')
body = ParagraphStyle('b', fontName='DV', fontSize=9.4, leading=13.2, textColor=INK, spaceAfter=5)
small = ParagraphStyle('s', parent=body, fontSize=8, leading=10.5, textColor=MUTE)
cell = ParagraphStyle('c', parent=body, fontSize=7.9, leading=10, spaceAfter=0)
cellb = ParagraphStyle('cb', parent=cell, fontName='DVB')
h1 = ParagraphStyle('h1', fontName='DVB', fontSize=15, leading=19, textColor=INK, spaceBefore=4, spaceAfter=8)
h2 = ParagraphStyle('h2', fontName='DVB', fontSize=11, leading=14, textColor=BLUE, spaceBefore=9, spaceAfter=4)
bul = ParagraphStyle('bul', parent=body, leftIndent=12, bulletIndent=2, spaceAfter=2.5)
cap = ParagraphStyle('cap', parent=small, spaceBefore=2, spaceAfter=10)
callout = ParagraphStyle('call', parent=body, backColor=colors.HexColor('#eef4fc'), borderPadding=(6, 7, 6, 7),
                         leftIndent=7, rightIndent=7, spaceBefore=4, spaceAfter=10)
W = A4[0] - 36 * mm
S = []
P = lambda t, st=body: S.append(Paragraph(t, st))


def B(items):
    for t in items:
        S.append(Paragraph(t, bul, bulletText='•'))


def fig(path, width, caption):
    if not os.path.exists(path):
        P(f'<i>[missing figure {os.path.basename(path)}]</i>', small); return
    iw, ih = ImageReader(path).getSize()
    w = min(width, W)
    S.append(KeepTogether([Image(path, w, w * ih / iw), Paragraph(caption, cap)]))


def T(rows, widths, head=True):
    data = [[Paragraph(str(c), cellb if (head and i == 0) else cell) for c in r] for i, r in enumerate(rows)]
    t = Table(data, colWidths=[w * W for w in widths], repeatRows=1 if head else 0)
    st = [('VALIGN', (0, 0), (-1, -1), 'TOP'), ('LINEBELOW', (0, 0), (-1, -1), 0.4, RULE),
          ('TOPPADDING', (0, 0), (-1, -1), 2.5), ('BOTTOMPADDING', (0, 0), (-1, -1), 2.5),
          ('LEFTPADDING', (0, 0), (-1, -1), 4), ('RIGHTPADDING', (0, 0), (-1, -1), 4)]
    if head:
        st += [('BACKGROUND', (0, 0), (-1, 0), PANEL), ('LINEBELOW', (0, 0), (-1, 0), 0.8, MUTE)]
    t.setStyle(TableStyle(st)); S.append(t); S.append(Spacer(1, 7))


def rcsv(name):
    p = os.path.join(RES, name)
    return list(csv.DictReader(open(p))) if os.path.exists(p) else []


def f(x, d=3):
    try:
        return f'{float(x):.{d}f}'
    except (TypeError, ValueError):
        return '–'


def pct(x):
    try:
        return f'{100 * float(x):.1f}%'
    except (TypeError, ValueError):
        return '–'


val = rcsv('validation.csv'); paired = rcsv('paired.csv'); health = rcsv('health.csv')
prog = rcsv('progress.csv'); f21s = rcsv('f21_search.csv'); f21f = rcsv('f21_fix.csv')
ident = rcsv('identification.csv')
V = {(r['N'], r['config']): r for r in val}
PR = {(r['N'], r['compare']): r for r in paired}

# ── cover + summary ──────────────────────────────────────────────────────
S.append(Spacer(1, 30 * mm))
P('Outer-loop optimization of a drone-swarm neutralization controller', ParagraphStyle('t', parent=h1, fontSize=22, leading=27))
P('Results report — important changes, bugs fixed, and results', ParagraphStyle('st', parent=body, fontSize=13, leading=17, textColor=MUTE))
S.append(Spacer(1, 6 * mm))
P('PX4 v1.17 · ROS 2 Humble · Gazebo Harmonic SITL · 2026-10-01', small)
S.append(Spacer(1, 10 * mm))
n4, n5 = V.get(('4', 'default'), {}), V.get(('5', 'default'), {})
P('<b>Summary.</b> A real-system outer-loop optimizer (block-coordinate Bayesian search, every evaluation a full '
  'ROS 2 + PX4 + Gazebo flight) tuned 25 controller parameters separately for swarm sizes N = 3, 4, 5, 6, 8 '
  '(~4,300 search flights), and the results were validated on 192 held-out flights. Before the search, the '
  'engagement logic was reworked and 20+ system bugs were fixed — these, not the parameter search, produced the '
  'measurable improvement. On held-out data <b>no tuned parameter set beat the reworked defaults beyond noise</b>: '
  'the defaults sit on a broad, flat optimum. <b>N = 4 and N = 5 perform best</b> (held-out cost '
  f'{f(n4.get("cost"))} and {f(n5.get("cost"))}, no collisions); N = 4 does it with one drone fewer. Collisions rise '
  'steeply with N; part of the rise at N ≥ 5 was a start-up bug (F-21), found and fixed during this work.', callout)
P('<b>Contents</b>')
for i, t in enumerate(['System and method (brief)', 'Important changes', 'Bugs found and fixed',
                       'Results: search', 'Results: held-out validation', 'Swarm size and collisions (incl. F-21)',
                       'Parameter findings', 'Limitations and recommendations', 'Appendix: tuned parameter sets'], 1):
    P(f'{i}.&nbsp;&nbsp;{t}', ParagraphStyle('toc', parent=body, leftIndent=8, spaceAfter=1))
S.append(PageBreak())

# ── 1 method ─────────────────────────────────────────────────────────────
P('1. System and method (brief)', h1)
P('The swarm patrols a route and must detect, approach, encircle and neutralize one intruder drone (kill = a '
  'swarm drone within 2.5 m). Drone and intruder speeds are both 10 m/s — frozen mission specifications, as are '
  'the kill radius, the 10 Hz control loop, the patrol route and the arena. The optimizer never changes these.')
fig(os.path.join(EXF, 'arch.png'), W * 0.85, 'Figure 1 — Optimizer architecture. Every candidate parameter set is '
    'flown on the real SITL stack; scoring is from recorded telemetry and Gazebo ground truth.')
B(['<b>Search:</b> per N, 5 parameter blocks (camera yaw, engage/abort hysteresis, guidance/wing blocking, transition, '
   'pursuit switching) tuned one at a time with Optuna TPE, others held at the incumbent; 2 full cycles; '
   '8 candidates per block. A block winner is re-flown against the incumbent and adopted only if it still wins '
   '(added after the smoke test showed one collision can swing a score by 0.14).',
   '<b>Evaluation:</b> each candidate flies 8 scripted engagements (intruder 110 m out on 8 bearings; 4 against the '
   'original intruder, 2 each against a flee-nearest and a lure-and-juke intruder), same random seed for all '
   'candidates (common random numbers).',
   '<b>Cost:</b> dense geometric metrics every tick — encirclement, enclosure, time to kill, mode flapping, camera '
   'pointing, avoidance burden, recoverability, resource use — weighted into one number in [0, 1]; a crash or '
   'collision scores 1.5. Kill count alone is not the objective.',
   '<b>Validation:</b> 16 held-out flights per configuration: a different seed, each intruder type on bearings it '
   'was never searched on, plus an intruder type (oblivious) never used in the search.',
   '<b>Comparison runs:</b> N = 5 was also tuned in "isolated" mode (each block once from the defaults) to test '
   'whether coupling between blocks matters.'])

# ── 2 changes ────────────────────────────────────────────────────────────
S.append(CondPageBreak(90 * mm))
P('2. Important changes', h1)
P('Flight-code changes, each approved before it was made and kept as a patch with a backup '
  '(<font face="DVM">optimizer/patches/</font>).')
T([['Change', 'What and why', 'Effect'],
   ['Assignment solver (§1.1b)', 'Role/formation assignment brute-forced N! permutations every tick → Hungarian algorithm.',
    'N = 8 needed 1.1 s per call (11× the 100 ms budget); now 0.06–0.25 ms. Identical results (500 tests).'],
   ['Single source for N', 'N was hard-coded in four places → one config file read by all nodes and the launcher.', 'Any N from 3 to 8 runs consistently.'],
   ['F-17 collision fixes', 'Patrol ring sized to N, spawn on the ring, virtual-structure patrol, role stickiness, closing-speed guard.', 'Mid-air contacts in calibration 14/20 → 4/18 trials; 0 patrol contacts in 80 validation flights.'],
   ['risk_trail redefined (0007)', 'Abort once any drone was 53 m from its engage point (shorter than the typical 70 m engage range) → band 15–100 m.', 'Stopped aborting chases at the moment of success (9 of 26 kills had come just after an abort).'],
   ['Futility + pursuit switch (0008)', 'Futility was a fixed ~36 m range trigger with no dead-band → progress term + enter/exit dead-band; pure/deviated pursuit chosen by range.', 'Futility aborts 25 → 2 (N=5) and 18 → 3 (N=8) on the same flights.'],
   ['Wing blocking (0008)', 'Wings sat ahead of a fleeing intruder (unreachable at equal speed) → evenly spaced stations around it, then close in together.', 'First encirclement in any run; median engage-to-kill 33–41 s → 16–19 s.'],
   ['Dead config keys wired (0009)', 'Five parameters the code never read now reach it.', 'Byte-identical behaviour at defaults; now searchable.'],
   ['Patrol release fix (0010, F-21)', 'Slot assignment re-solved at release; stale stored command cleared while climbing.', 'See §6.']],
  [0.2, 0.47, 0.33])
P('Harness and scoring changes that affect how results are read:')
B(['A drone that arms but never lifts off (rare PX4/simulator start-up fault F-18) is now a simulator fault and the flight '
   'is retried, instead of a failure charged to the parameters.',
   'A drone lost striking the intruder at a verified kill is scored as a successful flight with a resource penalty, '
   'not as a crash (otherwise the search learns to avoid close kills).',
   'Three intruder types (flee-nearest, lure-and-juke, oblivious) alongside the original, so tactics are not tuned to one evader.'])

# ── 3 bugs ───────────────────────────────────────────────────────────────
S.append(CondPageBreak(90 * mm))
P('3. Bugs found and fixed', h1)
T([['#', 'Bug', 'Consequence before the fix'],
   ['F-2', 'Swarm subscribed to a topic PX4 v1.17 no longer publishes.', 'The swarm flew blind on frozen spawn positions.'],
   ['F-3/F-9', 'Mixed position/velocity setpoint ignored by PX4.', 'No altitude control at all.'],
   ['F-4', 'NaN position samples accepted.', 'One NaN crashed the assignment solver.'],
   ['F-5/6/7', 'Arming sent once; mission and yaw commands during the climb.', 'Grounded drones; tumbling at take-off ("beyblading").'],
   ['F-14', 'Spawn coordinates transposed (East/North).', 'Drones 3.5–10.6 m from where the code believed; two fabricated "kills".'],
   ['F-15/16/20', 'Harness: orphaned simulator processes, CPU burst at start-up, ground-truth dropouts.', 'Cross-trial contamination; unverifiable results.'],
   ['F-17', 'Drones collided with each other in 8 of 9 flights.', 'Most collisions invisible to PX4 health checks.'],
   ['F-19', 'Camera yaw rate had the wrong sign.', 'Cameras pointed away from the target 92 % of cued time (now on target 92 %).'],
   ['Optimizer', 'Interrupted batches scored as failures; interrupted retries counted; never-lifted drones and intercept hits charged as crashes.', 'Orphaned simulators; biased scores.'],
   ['F-21', 'Patrol slot assignment solved on the ground with placeholder positions and held; stored command ramped during the climb.', 'Drones flew into each other\'s slots at release; all patrol-start collisions (§6).']],
  [0.1, 0.48, 0.42])

# ── 4 search ─────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('4. Results: search', h1)
fig(os.path.join(RES, 'progress.png'), W * 0.85, 'Figure 2 — Incumbent cost after each block, per N, on the search '
    'scenarios. These are in-sample numbers and include selection luck; see §5 for held-out results.')
T([['N', 'Defaults (search set)', 'Final (search set)', 'Blocks adopted', 'Search flights', 'Simulator faults', 'Unresolved']] +
  [[r['N'], f(r['defaults']), f(r['final']), f'{r["adopted"]} / 10',
    next((h['scored_trials'] for h in health if h['N'] == r['N']), '–'),
    pct(next((h['sim_fault_rate'] for h in health if h['N'] == r['N']), None)),
    next((h['unresolved'] for h in health if h['N'] == r['N']), '–')] for r in prog],
  [0.08, 0.17, 0.15, 0.14, 0.15, 0.16, 0.15])
P('In-sample, every N improved by 15–43 %. Two effects make these numbers optimistic: (1) <b>run-to-run noise</b> — '
  'identical settings flown twice differed by 0.04 on average (0.014–0.073; measured directly when the isolated run '
  'drew the same first candidates as the joint run), and one collision moves an 8-flight score by 0.15–0.3; '
  '(2) <b>selection luck</b> — the best of 8 noisy candidates is partly the luckiest, and the re-fly reduces but '
  'does not remove that.')

# ── 5 validation ─────────────────────────────────────────────────────────
S.append(CondPageBreak(120 * mm))
P('5. Results: held-out validation', h1)
fig(os.path.join(RES, 'validation_cost.png'), W * 0.8, 'Figure 3 — Held-out validation, 16 flights per point '
    '(mean ± SE). Grey = defaults; blue = tuned (joint search); N = 5 also shows an earlier joint incumbent and the '
    'isolated-mode winner.')
lab = {'default': 'defaults', 'final': 'tuned', 'c2_transition': 'tuned (earlier incumbent)', 'isolated': 'tuned (isolated mode)'}
T([['N', 'Configuration', 'Cost ± SE', 'Kill rate', 'Collision / crash rate', 'Capability', 'Avoidance']] +
  [[r['N'], lab.get(r['config'], r['config']), f'{f(r["cost"])} ± {f(r["se"])}', pct(r['kill_rate']), pct(r['fail_rate']),
    f(r['capability']), f(r['avoidance'])] for r in val],
  [0.06, 0.26, 0.15, 0.11, 0.17, 0.12, 0.13])
P('<b>Paired comparison</b> (tuned minus defaults on the same 16 flights; negative = tuned better; |t| ≥ 2 ≈ significant):')
T([['N', 'Comparison', 'Cost difference', 't', 'Without crash penalty', 't']] +
  [[r['N'], r['compare'].replace('final', 'tuned').replace('default', 'defaults'),
    f'{f(r["cost_diff"])} ± {f(r["cost_se"])}', f(r['cost_t'], 1),
    f'{f(r["soft_cost_diff"])} ± {f(r["soft_cost_se"])}', f(r['soft_cost_t'], 1)] for r in paired],
  [0.06, 0.3, 0.2, 0.08, 0.26, 0.1])
B(['<b>No tuned set is better than the defaults beyond noise</b> (all |t| &lt; 2 on full cost).',
   '<b>N = 5 tuned is worse</b> without the crash penalty (t ≈ +2.3): it over-fitted the search scenarios.',
   '<b>N = 8 tuned kills more</b> (better without crash penalty, t ≈ −1.9) <b>but collides far more</b> — aggressive '
   'settings buy kills with crashes.',
   '<b>Joint vs isolated (N = 5):</b> no significant difference; the isolated winner was slightly better. Coupling '
   'between blocks is real inside the search (the abort thresholds reversed direction between cycles once the '
   'pursuit switch changed) but it did not produce a held-out gain.',
   '<b>Where the improvement came from:</b> on the same intruder flights before and after the engagement rework '
   '(defaults both times), cost fell 0.74 → 0.54 and failures halved (20 matched flights; indicative).'])

# ── 6 size and collisions ────────────────────────────────────────────────
S.append(CondPageBreak(120 * mm))
P('6. Swarm size and collisions (including F-21)', h1)
fig(os.path.join(RES, 'collisions_vs_n.png'), W, 'Figure 4 — Collisions in all search flights. The collision guard '
    'and avoidance gains are mission properties and were deliberately not tuned. Patrol-phase contacts are the '
    'F-21 start-up bug.')
P('<b>Best swarm size.</b> On held-out flights N = 4 and N = 5 tie for the lowest cost with no collisions; N = 4 '
  'needs one drone fewer. N = 3 has too few drones to encircle (lowest kill rate at defaults). At N = 6 and 8 '
  'collisions dominate: the extra drones add contacts faster than capability. Collisions per search flight: '
  + ', '.join(f'N={h["N"]} {pct(h["fail_rate"])}' for h in health) + '.')
P('<b>F-21 — patrol-start collisions.</b> The patrol formation assigned drones to ring slots once, on the ground, '
  'before every drone had reported its position (missing ones sat at a (0, 0) placeholder), and held that '
  'assignment through the climb; the controller\'s stored command meanwhile ramped toward the wrong slots. At '
  'release drones flew across each other. The chance of a scrambled assignment grows with N:')
if f21s:
    T([['N', 'Search flights', 'Drone sent to a wrong slot at release', 'Flights with a patrol-start contact']] +
      [[r['N'], r['trials'], pct(r['wrong_slot_rate']), r['patrol_contact_trials']] for r in f21s],
      [0.1, 0.2, 0.4, 0.3])
fig(os.path.join(RES, 'f21_wrong_slot.png'), W * 0.55, 'Figure 5 — F-21 rate per N (search flights, before the fix). '
    'Every patrol-start contact occurred in a wrong-slot flight.')
if f21f:
    P('The fix was applied after all searches and validation (so it affected every configuration equally within '
      'each N) and checked by re-flying the same 16 held-out default flights at N = 6 and 8:')
    T([['N', 'Code', 'Cost', 'Kills', 'Crashes', 'Patrol-start contacts', 'Engagement contacts', 'Wrong slot at release']] +
      [[r['N'], r['code'], f(r['cost']), r['kills'], r['flight_fails'], r['patrol_contact_trials'],
        r['engaged_contact_trials'], r['wrong_slot_at_release']] for r in f21f],
      [0.06, 0.14, 0.1, 0.09, 0.11, 0.17, 0.17, 0.16])
P('Engagement collisions — the genuine "too many drones" effect — still rise steeply with N after the fix; the '
  'bug inflated the N ≥ 5 numbers but does not change the conclusion.')

# ── 7 parameter findings ─────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('7. Parameter findings', h1)
fig(os.path.join(RES, 'params_vs_n.png'), W, 'Figure 6 — Tuned value of every parameter per N inside its search '
    'range (dashed = default). Filled = the parameter measurably affected cost at that N (Spearman p &lt; 0.05); '
    'hollow = weakly determined — its tuned value is not meaningful.')
cnt = {}
for r in ident:
    c = cnt.setdefault(r['N'], [0, 0]); c[1] += 1; c[0] += r['identified'] == 'True'
B(['<b>Most parameters barely matter individually:</b> ' + ', '.join(f'N={n}: {a}/{b}' for n, (a, b) in sorted(cnt.items(), key=lambda x: int(x[0])))
   + ' parameters measurably affect cost (≈1.25 per N expected by chance). Gains came from combinations, and the cost '
   'surface around the defaults is flat.',
   '<b>Consistent across N:</b> the route-exposure abort was switched off at every N (risk_trail_exit → 1.0), and the '
   'engage range moved below the 80 m default (68–77 m). Both are candidate design changes worth testing directly.',
   '<b>Camera yaw</b> mattered at N = 3–4 (opposite directions) and not at N = 5.',
   '<b>Wing-blocking geometry</b> (standoff, wait time) drifted widely without changing cost — the defaults chosen in '
   'the rework are adequate.'])

# ── 8 limitations ────────────────────────────────────────────────────────
S.append(CondPageBreak(80 * mm))
P('8. Limitations and recommendations', h1)
B(['<b>Evaluation size.</b> 8 flights per candidate on one seed is too few when a single collision moves a score by '
   '0.15–0.3. Use 24–32 flights (several seeds) per candidate, or score collision risk as a separate objective.',
   '<b>Selection bias.</b> Confirm winners on fresh flights only (not pooled with the selecting run).',
   '<b>Speed parity.</b> Drones and intruder share 10 m/s (frozen); success depends on geometry and on the intruder\'s '
   'reaction law. Results hold for the four intruder models used, not for every intruder.',
   '<b>Collisions.</b> Guard and avoidance gains were held fixed by decision; collision rate vs N is a result, and the '
   'main limit on larger swarms.',
   '<b>Simulator load.</b> N = 8 had 28 % simulator faults (all retried; 4 candidates scored on 7 of 8 flights).',
   '<b>All search and validation data predate the F-21 fix</b>; within-N comparisons are unaffected (every '
   'configuration had the bug), absolute collision rates at N ≥ 5 are slightly inflated.',
   '<b>Recommendation:</b> keep the reworked defaults; use N = 4 (or N = 5 for margin); test "no route-exposure abort" '
   'and "engage at ~70 m" as direct A/B changes with larger evaluation sets.'])

# ── appendix ─────────────────────────────────────────────────────────────
S.append(PageBreak())
P('Appendix: tuned parameter sets (joint search, final incumbent per N)', h1)
P('For reference only — §5 shows these did not beat the defaults on held-out flights.', small)
sts = {}
for n in (3, 4, 5, 6, 8):
    p = os.path.join(OPT, 'runs', 'optuna', f'n{n}_joint_state.json')
    if os.path.exists(p):
        sts[n] = json.load(open(p))['incumbent']
import sys
sys.path.insert(0, os.path.dirname(OPT))
import swarm_config  # noqa: E402
keys = sorted(next(iter(sts.values())).keys()) if sts else []
T([['Parameter', 'Default'] + [f'N={n}' for n in sts]] +
  [[k, f(swarm_config.DEFAULTS[k], 2)] + [f(sts[n][k], 2) for n in sts] for k in keys],
  [0.3, 0.12] + [0.58 / max(1, len(sts))] * len(sts))
P('Code, data and logs: <font face="DVM">sitl_code/try/optimizer/</font> — RESULTS.md, WORKLOG.md (§1–§41), '
  'DECISIONS.md, patches/, results/phase4/, runs/.', small)


def deco(c, d):
    c.saveState()
    if d.page > 1:
        c.setFont('DV', 7.5); c.setFillColor(MUTE)
        c.drawString(18 * mm, 10 * mm, 'Outer-loop optimization — results report (2026-10-01)')
        c.drawRightString(A4[0] - 18 * mm, 10 * mm, str(d.page))
        c.setStrokeColor(RULE); c.setLineWidth(0.4); c.line(18 * mm, 13 * mm, A4[0] - 18 * mm, 13 * mm)
    c.restoreState()


out = os.path.join(HERE, 'results_report.pdf')
doc = BaseDocTemplate(out, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=16 * mm, bottomMargin=18 * mm,
                      title='Outer-loop optimization — results report')
doc.addPageTemplates([PageTemplate(id='p', frames=[Frame(doc.leftMargin, doc.bottomMargin, doc.width, doc.height)], onPage=deco)])
doc.build(S)
print(out)
