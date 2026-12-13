#!/usr/bin/env python3
"""Build optimizer_explainer.pdf (2026-09-28). Figures in fig/ (dot + charts.py).
Smoke-test numbers come from smoke.json (written after the smoke search)."""
import json, os
from reportlab.lib.pagesizes import A4
from reportlab.lib.units import mm
from reportlab.lib import colors
from reportlab.lib.styles import ParagraphStyle
from reportlab.lib.enums import TA_LEFT
from reportlab.platypus import (BaseDocTemplate, PageTemplate, Frame, Paragraph, Spacer, Image,
                                Table, TableStyle, PageBreak, KeepTogether, CondPageBreak)
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.lib.fonts import addMapping

HERE = os.path.dirname(os.path.abspath(__file__))
FIG = os.path.join(HERE, 'fig')
D = '/usr/share/fonts/truetype/dejavu/'
pdfmetrics.registerFont(TTFont('DV', D + 'DejaVuSans.ttf'))
pdfmetrics.registerFont(TTFont('DVB', D + 'DejaVuSans-Bold.ttf'))
pdfmetrics.registerFont(TTFont('DVI', D + 'DejaVuSans-Oblique.ttf'))
pdfmetrics.registerFont(TTFont('DVBI', D + 'DejaVuSans-BoldOblique.ttf'))
pdfmetrics.registerFont(TTFont('DVM', D + 'DejaVuSansMono.ttf'))
addMapping('DV', 0, 0, 'DV'); addMapping('DV', 1, 0, 'DVB'); addMapping('DV', 0, 1, 'DVI'); addMapping('DV', 1, 1, 'DVBI')

INK = colors.HexColor('#0b0b0b'); MUTE = colors.HexColor('#52514e'); RULE = colors.HexColor('#d6d5cf')
BLUE = colors.HexColor('#2a78d6'); PANEL = colors.HexColor('#f4f3ef')

body = ParagraphStyle('b', fontName='DV', fontSize=9.4, leading=13.2, textColor=INK, spaceAfter=5)
small = ParagraphStyle('s', parent=body, fontSize=8, leading=10.5, textColor=MUTE)
cell = ParagraphStyle('c', parent=body, fontSize=8, leading=10.2, spaceAfter=0)
cellb = ParagraphStyle('cb', parent=cell, fontName='DVB')
h1 = ParagraphStyle('h1', fontName='DVB', fontSize=15, leading=19, textColor=INK, spaceBefore=4, spaceAfter=8)
h2 = ParagraphStyle('h2', fontName='DVB', fontSize=11, leading=14, textColor=BLUE, spaceBefore=10, spaceAfter=4)
bul = ParagraphStyle('bul', parent=body, leftIndent=12, bulletIndent=2, spaceAfter=2.5)
code = ParagraphStyle('code', fontName='DVM', fontSize=7.8, leading=10, textColor=INK, backColor=PANEL,
                      borderPadding=(4, 5, 4, 5), leftIndent=5, rightIndent=5, spaceBefore=3, spaceAfter=8)
cap = ParagraphStyle('cap', parent=small, spaceBefore=2, spaceAfter=10)
callout = ParagraphStyle('call', parent=body, backColor=colors.HexColor('#eef4fc'), borderColor=BLUE,
                         borderWidth=0, borderPadding=(6, 7, 6, 7), leftIndent=7, rightIndent=7, spaceBefore=4, spaceAfter=10)

W = A4[0] - 36 * mm
S = []
P = lambda t, st=body: S.append(Paragraph(t, st))
def B(items):
    for t in items: S.append(Paragraph(t, bul, bulletText='•'))
def C(t): S.append(Paragraph(t.replace('\n', '<br/>').replace('  ', '&nbsp;&nbsp;'), code))
def fig(name, width, caption):
    from reportlab.lib.utils import ImageReader
    iw, ih = ImageReader(os.path.join(FIG, name + '.png')).getSize()
    w = min(width, W); h = w * ih / iw
    S.append(KeepTogether([Image(os.path.join(FIG, name + '.png'), w, h), Paragraph(caption, cap)]))
def T(rows, widths, head=True):
    data = [[Paragraph(str(c), cellb if (head and i == 0) else cell) for c in r] for i, r in enumerate(rows)]
    t = Table(data, colWidths=[w * W for w in widths], repeatRows=1 if head else 0)
    st = [('VALIGN', (0, 0), (-1, -1), 'TOP'), ('LINEBELOW', (0, 0), (-1, -1), 0.4, RULE),
          ('TOPPADDING', (0, 0), (-1, -1), 3), ('BOTTOMPADDING', (0, 0), (-1, -1), 3),
          ('LEFTPADDING', (0, 0), (-1, -1), 4), ('RIGHTPADDING', (0, 0), (-1, -1), 4)]
    if head: st += [('BACKGROUND', (0, 0), (-1, 0), PANEL), ('LINEBELOW', (0, 0), (-1, 0), 0.8, MUTE)]
    t.setStyle(TableStyle(st)); S.append(t); S.append(Spacer(1, 8))

smoke = json.load(open(os.path.join(HERE, 'smoke.json'))) if os.path.exists(os.path.join(HERE, 'smoke.json')) else None

# ── cover ────────────────────────────────────────────────────────────────
S.append(Spacer(1, 40 * mm))
P('Outer-loop optimizer', ParagraphStyle('t', parent=h1, fontSize=26, leading=31))
P('How it works, what was tested before the long runs, and what changed', ParagraphStyle('st', parent=body, fontSize=13, leading=17, textColor=MUTE))
S.append(Spacer(1, 8 * mm))
P('PX4 v1.17 · ROS 2 Humble · Gazebo Harmonic swarm-vs-intruder SITL<br/>Companion to the report — 2026-09-28', small)
S.append(Spacer(1, 14 * mm))
P('<b>How to use this document.</b> Each section is written so it can be lifted into the report: the '
  'figures are also in <font face="DVM">docs/explainer/fig/</font> as PNG and vector PDF. Numbers are taken '
  'from the project logs (<font face="DVM">WORKLOG.md</font>, <font face="DVM">RESULTS.md</font>, '
  '<font face="DVM">DECISIONS.md</font>); the section each number comes from is given so it can be cited '
  'or re-checked.', callout)
P('<b>Contents</b>', body)
for i, t in enumerate(['What the optimizer does, in one page', 'Architecture: three layers around the real simulator',
                       'One trial, start to verdict', 'What is tuned — and what is not',
                       'The evaluation set and the enemy types', 'The cost function',
                       'The search: block-coordinate TPE, joint and isolated', 'The road to the long runs: tests and changes',
                       'The smoke test', 'The full campaign: plan, budget, operation',
                       'From runs to report: deliverables', 'Caveats to state in the report', 'Appendix: file map'], 1):
    P(f'{i}.&nbsp;&nbsp;{t}', ParagraphStyle('toc', parent=body, leftIndent=8, spaceAfter=1.5))
S.append(PageBreak())

# ── 1 ────────────────────────────────────────────────────────────────────
P('1. What the optimizer does, in one page', h1)
P('The swarm controller has roughly two dozen tunable constants — camera-yaw gains, engage/abort thresholds, '
  'guidance angles, wing-blocking geometry, transition speeds, the pursuit-law switch. They interact, and '
  'their best values plausibly depend on the swarm size N. The optimizer finds good values <b>per N</b> by '
  'flying the <b>real</b> system many times and measuring the result. It treats the whole stack as a black box:')
C('propose parameters θ  →  write them into the real ROS 2 swarm node\n'
  '→  start real Gazebo + real PX4 SITL vehicles  →  fly a real engagement\n'
  '→  record real telemetry + Gazebo ground truth  →  compute one cost number\n'
  '→  update the search  →  repeat')
P('Three rules shape everything that follows:')
B(['<b>No proxy as evidence.</b> A fast Python re-implementation of the control laws may be used to debug a '
   'design, never to judge one. Every number that decides a parameter comes from the full ROS 2 + PX4 + Gazebo stack '
   '(SPEC §0). Timing, message plumbing and PX4 lag are exactly what a proxy hides — and this project hit several '
   'bugs that only the real stack showed (e.g. the standoff overshoot, §8).',
   '<b>Frozen mission specs.</b> Drone speed 10 m/s, kill radius 2.5 m, 10 Hz loop, the enemy\'s speed and '
   'reaction radius, patrol route and arena are never tuned. If a result is only reachable by changing one, that '
   'is reported as a finding (SPEC §2).',
   '<b>Per-N answers.</b> The search is run separately for N = 3, 4, 5, 6, 8, so the report can show whether the '
   'optimum genuinely depends on swarm size (SPEC §4, §7).'])
P('<b>The search in brief.</b> Tunables are grouped into five blocks. For one N, the optimizer tunes one block at '
  'a time with Optuna\'s TPE sampler while the others are held at the current best ("incumbent"), then moves to '
  'the next block, and goes round all five blocks twice (block-coordinate ascent). Each candidate parameter set is '
  'flown on the same 8 engagement scenarios (4 against the original enemy, 2 each against two other enemy types) '
  'and scored by the mean trial cost. A second, "isolated" run at N=5 tunes each block once from the defaults '
  'without carrying anything over, to measure whether the coupling between blocks matters.')
P('<b>Scale.</b> One candidate = 8 real trials ≈ 5–6 minutes of wall time on 4 parallel simulator stacks. One '
  'full joint search for one N = 2 cycles × 5 blocks × 8 candidates = 80 candidates = 640 trials.')

# ── 2 ────────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('2. Architecture: three layers around the real simulator', h1)
fig('arch', W, 'Figure 1 — Software layers. Layer 3 decides what to fly, Layer 2 flies it in parallel and '
    'robustly, Layer 1 is one real simulation. Scoring is offline, from files, so the cost can be re-weighted '
    'without re-flying anything.')
T([['Layer', 'Program', 'Responsibility'],
   ['3 — search', 'optimize.py', 'Block-coordinate loop; one Optuna TPE study per block (SQLite database); keeps the incumbent and a resumable state file; sends batches of 2 candidates.'],
   ['2 — campaign', 'campaign.py', 'Runs a list of trials on 4 namespace-isolated stacks; validates every parameter set first; staggers starts by 20 s; retries simulator faults only; appends every attempt to manifest.jsonl so it can resume.'],
   ['1 — trial', 'run_isolated.sh → run_trial.sh', 'Brings up XRCE agent, Gazebo, N+1 PX4 vehicles; checks spawn poses against Gazebo; starts swarm + enemy nodes and recorders; flies; tears down; guarantees no stray processes.'],
   ['scoring', 'trial_summary.py, metrics.py, cost.py', 'Verdict (OK / FLIGHT_FAIL / INVALID_SIM / INCOMPLETE), the SPEC §5 metrics, then a scalar cost and a 4-number Pareto vector.']],
  [0.15, 0.25, 0.60])
P('<b>Why isolated stacks.</b> Each trial runs inside its own Linux user/net/mount/pid namespaces. Without that, '
  'a second simulator would attach to the first one\'s world and an orphaned node could keep commanding the next '
  'trial\'s vehicles — early in the project this alone was the difference between every vehicle flipping and '
  'every vehicle flying (RESULTS §1). Measured capacity: ~5 CPU cores per 6-vehicle stack; 5 stacks caused '
  'occasional simulator starvation, so 4 is the default (RESULTS §2.4).')

# ── 3 ────────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('3. One trial, start to verdict', h1)
fig('trial', W * 0.78, 'Figure 2 — Lifecycle of one trial. Only simulator faults are retried; a flight failure '
    'is a real result and is scored.')
T([['Verdict', 'Meaning', 'How it is used'],
   ['OK', 'Valid simulation; the swarm flew the whole trial without failure.', 'Scored: soft cost in [0, 1].'],
   ['FLIGHT_FAIL', 'Valid simulation, but the swarm failed: body contact between drones (Gazebo ground truth), attitude failure, PX4 failsafe, loop overrun, node exception, a drone that never flew.', 'Scored at the hard-fail penalty 1.5 — above any soft cost, so no parameter set can buy performance with crashes. Never retried: retrying until it passes would hide exactly what must be seen.'],
   ['INVALID_SIM', 'The simulator misbehaved (IMU starvation, real-time factor sag, ground-truth stream stopped).', 'Not scored; retried (up to 3).'],
   ['INCOMPLETE / TIMEOUT', 'Never reached flight, or hung.', 'Not scored; retried.']],
  [0.17, 0.45, 0.38])
P('<b>The scenario inside a trial.</b> The enemy starts 110 m from the swarm on a fixed bearing — beyond the '
  'swarm\'s 100 m sensor range, so detection happens in flight. The swarm patrols, detects, confirms with the '
  'camera, engages. The trial lasts up to 90 s of flight and stops 5 s after a verified kill. Wall time is '
  '95–185 s per trial including ~35 s bring-up and ~10 s teardown (RESULTS §2.3–2.4).')

# ── 4 ────────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('4. What is tuned — and what is not', h1)
P('The search space is <font face="DVM">search_space.yaml</font>. Blocks follow the SPEC §3 variable groups. '
  'Exit thresholds are searched as an offset from the entry threshold, so a candidate can never have exit '
  '&lt; entry (a proper two-sided dead-band by construction).')
T([['Block (SPEC group)', 'Parameter', 'Range', 'Controls'],
   ['yaw (1)', 'k_yaw, omega_max_deg', '0.5–4.0; 15–90°/s', 'Camera cueing gain and rate cap'],
   ['hysteresis (2)', 'rho_engage / rho_disengage', '50–95 m; +5–40 (≤ 100)', 'Engage / give-up range'],
   ['', 'risk_trail_enter / exit', '0.5–0.95; +0–0.3', 'Abort when the chase drags the swarm too far'],
   ['', 'futility_enter / exit', '0.45–0.85; +0–0.3', 'Abort when the chase is not closing'],
   ['', 'futility_window_s, futility_closing_ref', '1–4 s; 0.5–4 m/s', 'How "closing" is measured'],
   ['guidance (3)', 'alpha_wing_deg, alpha_faker_deg', '10–80°; 30–120°', 'Deviation angles of wings / fakers'],
   ['', 'cutoff_radius_scale', '0.05–0.3', 'Cut-off geometry size'],
   ['', 'block_standoff, block_ready_tol', '12–35 m; 2–8 m', 'Wing-blocking ring radius and "in place" tolerance'],
   ['', 'block_max_wait_s, block_close_speed', '4–20 s; 3–10 m/s', 'When the ring closes'],
   ['', 'block_brake_accel', '1.5–6 m/s²', 'Inward speed cap (prevents overshoot)'],
   ['transition (4–5)', 'formation_margin, staging_speed_frac', '1.0–1.6; 0.4–1.0', 'Staging gate into attack formation'],
   ['', 'formation_speed_frac, formation_k', '0.5–1.0; 0.5–2.5', 'Speed and gain of the transition'],
   ['switching (6)', 'dp_range_exit / dp_range_enter', '8–40 m; +0–25 (≤ 80)', 'Pure pursuit ↔ deviated pursuit by range'],
   ['', 'reduced_team_risk', '0.3–0.85', 'When the attack team drops to 3 drones']],
  [0.17, 0.33, 0.22, 0.28])
P('<b>Deliberately not searched</b> — and the reason, which the report should state:')
T([['Item', 'Why it is fixed'],
   ['v_max 10 m/s, rho_kill 2.5 m, DT 0.1 s, enemy speed / 15 m reaction radius / behaviour, patrol route, arena', 'SPEC §2 frozen mission specs. Changing them would answer an easier question than the one asked.'],
   ['Collision guard and avoidance gains (rho_safe, rho_obs_safe, weights 2.0 / 5.0)', 'User decision 2026-09-24: inherited properties of the overall mission. Collisions rising with N is reported as a result.'],
   ['confirm_ticks, formation_d, feint alternation, anchor/support midpoint tactic', 'SPEC §7 "found but not requested": listed, not tuned without explicit approval.']],
  [0.5, 0.5])

# ── 5 ────────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('5. The evaluation set and the enemy types', h1)
P('Every candidate is flown on exactly the same 8 trials (<font face="DVM">optimize.yaml</font>): same spawn '
  'bearings, same enemy random seed. This is <b>common random numbers</b> — two candidates are compared on '
  'identical situations, so a difference in cost is due to the parameters, not the luck of the draw.')
fig('evalset', W * 0.62, 'Figure 3 — The 8 evaluation trials. Every trial has exactly one enemy; the enemy type '
    'varies between trials so the tuned tactics do not over-fit one evader.')
T([['Enemy', 'File', 'Behaviour', 'Role'],
   ['go1', 'code_enemy_go1.py', 'Oblivious: wanders, never reacts to the swarm.', 'Held out (validation only)'],
   ['go2', 'code_enemy_go2.py', 'Original, SPEC-frozen: wanders at 3 m/s; inside 15 m flees the swarm centroid at full speed; releases beyond 25 m.', '4 of 8 trials'],
   ['go3', 'code_enemy_go3.py', 'Flees the nearest drone instead of the centroid.', '2 of 8 trials'],
   ['go4', 'code_enemy_go4.py', 'Lure and juke: reads the closest drone\'s heading, draws it away from its team, then sidesteps at the last moment so it overcommits and loses touch with the swarm.', '2 of 8 trials']],
  [0.08, 0.2, 0.52, 0.2])
P('All variants share go2\'s speed cap, arena, reaction radius and wander law; only the reaction differs '
  '(<font face="DVM">enemy_variants.py</font>). The type is chosen by one character: '
  '<font face="DVM">--enemy 3</font> runs <font face="DVM">code_enemy_go3.py</font>. '
  '<b>Why several enemies:</b> the user\'s standing constraint (2026-09-24) — "this enemy is just one type of '
  'enemy; we should not base our neutralisation on this enemy." The swarm code uses only observed enemy position '
  'and velocity, never the enemy\'s law.')
P('<b>Held out for validation</b> (never seen by the search): seed 2, the other bearings for each enemy type, and '
  'the go1 enemy. A candidate is never judged on the data it was chosen on.')

# ── 6 ────────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('6. The cost function', h1)
P('Kill count alone is a poor objective: it is binary and sparse over 8 trials, and rewards anything that happens '
  'to connect. The cost is built instead from <b>dense geometric measures computed every tick</b> (SPEC §5), '
  'grouped into five groups. Every term is a "badness" in [0, 1] (value ÷ scale, clipped), so weights are '
  'directly comparable.')
fig('cost', W * 0.5, 'Figure 4 — Cost structure (cost_weights.yaml). Group weights are judgement; term scales '
    'were calibrated on the 80-trial baseline campaign.')
B(['<b>Trial cost</b> = weighted mean of the group scores (0 = ideal). A FLIGHT_FAIL trial costs 1.5 instead.',
   '<b>Candidate score</b> = mean cost over its 8 trials (flight failures counted at 1.5), with standard error, kill rate and fail rate stored alongside.',
   '<b>"Never engage" loophole closed.</b> A swarm that ignores the enemy would score 0 on resource and recoverability and beat every swarm that tried. So: enemy in sensor range + no engagement = worst score on capability, resource and recoverability.',
   '<b>Calibration rule</b> (2026-09-22, on validation_v1): keep a term\'s scale unless the defaults\' 95th percentile already exceeds 80 % of it; then scale = 1.25 × p95. Four scales changed. This keeps room to see both improvement and deterioration.',
   '<b>Pareto vector</b> — capability, resource, recoverability, avoidance — is kept separately for the Pareto front across N.',
   '<b>Re-weighting is free:</b> everything is recomputed from trial files with <font face="DVM">cost.py</font>; no re-flying.'])

# ── 7 ────────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('7. The search: block-coordinate TPE, joint and isolated', h1)
P('<b>Why blocks.</b> The groups are coupled (SPEC §4): hysteresis decides how long guidance has to work; team '
  'size depends on risk thresholds; yaw speed decides how early detection is confirmed. A single 24-dimensional '
  'search would need far more than 80 evaluations; tuning each group once and composing them ignores the '
  'coupling. Block-coordinate ascent is the middle road: small searches, repeated in cycles, each on top of the '
  'latest best of all the others.')
fig('search', W * 0.62, 'Figure 5 — Joint mode (the main search), per N.')
B(['<b>TPE</b> (Tree-structured Parzen Estimator, Optuna 5.0): after 4 start-up samples it models "good" vs '
   '"bad" regions of the block\'s parameter space and samples where good is more likely. Suited to noisy, '
   'expensive, bounded problems with ~10 evaluations per study.',
   '<b>Incumbent re-measured.</b> Candidate #0 of every block is the current incumbent, flown on the same 8 trials. A '
   'block\'s winner is adopted only if it beats that fresh measurement — so noise in an old score cannot lock in.',
   '<b>Winner confirmed before adoption</b> (added 2026-09-28 after the smoke test, §9). If the block\'s best is not the incumbent, both are flown once more on the same 8 trials and compared on the pooled 16 trials each. A winner that only won by a lucky run — or against an incumbent unlucky enough to collide — is not adopted. Cost: one extra batch (~11 min) per block.',
   '<b>Batches of 2 with constant liar.</b> Two candidates are flown together (16 trials keep 4 stacks busy). While '
   'the first is pending, TPE pretends it scored badly so the second is not sampled on top of it.',
   '<b>Crash-safe.</b> Optuna state lives in SQLite; progress in a state file written after every block; a batch\'s '
   'campaign folder is named from a hash of its candidates, so an interrupted batch resumes its finished trials. '
   'Worst case one batch (~10 min) is lost.'])
fig('isolated', W * 0.6, 'Figure 6 — Isolated mode (comparison run, N = 5): each block tuned once from the '
    'defaults, nothing carried between blocks, winners combined at the end.')
P('<b>Joint vs isolated</b> is a required deliverable (SPEC §4): if the joint optimum is clearly better than the '
  'combined isolated winners, the coupling matters in practice; if not, it is mostly theoretical.')

# ── 8 ────────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('8. The road to the long runs: tests and changes', h1)
P('Nothing was optimized until the system flew correctly, the measurements were trusted, and the tactics had '
  'a chance to work. The sequence of gates:')
fig('smoke', W * 0.72, 'Figure 7 — Gates passed before the long runs. Each one found real problems.')
P('8.1 Prerequisites and bugs fixed (these are fixes, not tuning)', h2)
T([['#', 'Problem', 'Consequence if left'],
   ['§1.1(b)', 'Role assignment brute-forced all N! permutations every tick.', 'At N=8: 1.1 s per call = 11× the 100 ms budget → PX4 failsafe. Replaced by the Hungarian algorithm (identical cost on 500 random tests, 0.06–0.25 ms).'],
   ['§1.1(a)', 'N hard-coded in four places.', 'Silent disagreement between nodes and launcher. Now one source (swarm_config.py), checked at N = 3–8.'],
   ['F-2', 'Swarm subscribed to a topic name PX4 v1.17 no longer publishes.', 'The swarm flew blind on frozen spawn positions.'],
   ['F-3/F-9', 'Mixed position/velocity setpoint ignored by PX4.', 'No altitude command at all. Now pure velocity control; all vehicles hold 10.2 m.'],
   ['F-4', 'NaN samples during EKF resets accepted.', 'One NaN crashes the assignment solver.'],
   ['F-5/6/7', 'Arming sent once; mission commands during climb.', 'Drones left on the ground; yawing during takeoff.'],
   ['F-14', 'Spawn poses transposed East/North.', 'Drones 3.5–10.6 m from where the nodes believed — fabricated two "kills".'],
   ['F-17', 'Drones collided with each other in 8 of 9 trials.', 'Patrol ring, spawn, role stickiness, closing-speed guard. Patrol contacts: 0 in 80 trials afterwards.'],
   ['F-19', 'Camera yaw rate had the wrong sign (ENU vs NED).', 'Cameras pointed away from the target 92 % of cued time; now on target 92 %.'],
   ['F-15/16/20', 'Harness: orphaned processes, CPU burst at start, ground-truth dropouts.', 'Cross-trial contamination and unverifiable results. Guarded.']],
  [0.1, 0.4, 0.5])
P('8.2 Baseline at production defaults (validation_v1, 2026-09-22)', h2)
P('80 trials (N = 3, 4, 5, 6, 8 × 8 bearings × 2 seeds). Passed the SPEC §6.3 gate at every N: 0 node exceptions, '
  '0 in-flight loop overruns, 0 swarm failsafes, no NaN in 398 k telemetry rows. It also re-observed the '
  'problems SPEC §3 predicted: engagements flapping on and off, <b>no encirclement at any N</b>, and 9 of 26 '
  'kills landing just after the swarm had aborted.')
fig('baseline', W, 'Figure 8 — The baseline the optimizer must beat. N = 8 is not safe at defaults: 7 of 16 trials '
    'had a swarm–swarm contact.')
P('8.3 Engagement rework before searching (patches 0007–0009, 2026-09-24)', h2)
P('Diagnosis on the baseline showed that two abort rules were cutting off engagements that were succeeding, and that '
  'the wing geometry could never block an equal-speed enemy. Searching thresholds on top of broken rules would '
  'only have measured noise, so the rules were fixed first (each approved by the user):')
T([['Change', 'Before', 'After', 'Evidence'],
   ['risk_trail (0007)', 'Aborted once any drone was 53 m from its engage point — shorter than the typical 70 m engage range. Nearest drone median 10.8 m from the enemy at abort.', 'Band 15–100 m, /85: abort at 87 m.', '129 aborts analysed (DECISIONS 2026-09-24)'],
   ['futility (0008)', 'Worked out to a fixed ~36 m range trigger for a fleeing enemy (predicted from the formula, confirmed: median 35.6 m over 235 aborts). Same enter/exit threshold → flapping.', 'Distance scale 100 + a progress term (is the nearest drone closing?) + separate enter 0.7 / exit 0.8.', 'Futility aborts 25→2 (N=5), 18→3 (N=8)'],
   ['PP/DP switch (0008)', 'Switched on risk_trail; config keys never read.', 'By range to the nearest attacker: deviated pursuit beyond 30 m, pure pursuit inside 20 m.', 'Keys now searched'],
   ['Wing blocking (0008)', 'Wing slots sat ahead of a fleeing enemy — unreachable at equal speed; all attackers stayed on one side.', 'Main + wings take evenly spaced stations round the enemy at a standoff, then close together on an intercept course.', 'First encirclement in any run; kills 2× faster'],
   ['Dead keys (0009)', 'Five config values nothing read.', 'Wired, so the search can move them.', 'Byte-identical behaviour at defaults']],
  [0.15, 0.33, 0.29, 0.23])
fig('rework', W, 'Figure 9 — rework_check (32 real trials): wing blocking vs the old cordon wings vs baseline. '
    'Small samples (8 trials per bar group) — a direction, not a final result.')
P('<b>A lesson for the report:</b> a quick kinematic model found three design bugs in the wing blocking before '
  'any simulator time was spent, but it could <i>not</i> show the fourth — with ~0.6 s of PX4 lag, drones '
  'overshot the 20 m standoff to 13–15 m and scared the enemy off before the ring formed. Only the real stack '
  'showed it; the fix was the inward speed cap (block_brake_accel, now searched). This is the SPEC §0 argument '
  'against optimizing a proxy, observed directly.')

# ── 9 ────────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('9. The smoke test', h1)
P('<b>Purpose.</b> A deliberately tiny real search that exercises every moving part of Figure 1 once, end to end, '
  'before committing days of compute: N = 5, one block (yaw), 2 candidates (the incumbent + one TPE sample), '
  '16 real trials, separate state (<font face="DVM">--tag smoke</font>) so it never mixes with real results.')
C('python3 optimize.py run --n 5 --tag smoke --max-steps 1 --per-block 2 --batch 2')
P('<b>What it must show:</b>')
B(['both candidates receive a finite score, with kill and fail rates;',
   'the campaign folder appears under <font face="DVM">runs/campaigns/opt/n5/</font> with 16 final trials;',
   'the state file and Optuna database are written, and <font face="DVM">optimize.py show</font> prints them;',
   '<b>stop and resume:</b> Ctrl-C mid-batch leaves no simulator running, and a second <font face="DVM">run</font> resumes the same batch (finished trials skipped) instead of starting over.'])
P('<b>Why the stop/resume check matters.</b> The first smoke attempt (2026-09-24) was stopped at end of day and '
  'exposed a real bug: the campaign returned normally after the stop, the driver scored the batch as a failure '
  'and launched the next one — whose simulator was orphaned when the driver exited. Fixed (the driver now treats '
  'an interrupted batch as an interruption); the rerun proves the fix on the real stack.')
if smoke:
    P('<b>Result (2026-09-28).</b>', body)
    T(smoke['table'], smoke['widths'])
    for line in smoke.get('notes', []):
        P(line)
else:
    P('<i>Result: pending.</i>')

# ── 10 ───────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('10. The full campaign: plan, budget, operation', h1)
per_cand = smoke['min_per_candidate'] if smoke else 6.0
jt = (80 + 20) * per_cand / 60; it = (41 + 10) * per_cand / 60   # + confirmation (2 candidates per block)
T([['Run', 'Candidates', 'Trials', f'Wall time (≈{per_cand:.1f} min / candidate)'],
   ['Joint search, one N (2 cycles × 5 blocks × (8 + 2 confirm))', '≤ 100', '≤ 800', f'≈ {jt:.1f} h'],
   ['Joint, all five N (3, 4, 5, 6, 8)', '≤ 500', '≤ 4 000', f'≈ {5 * jt:.0f} h'],
   ['Isolated, N = 5 (5 × (8 + 2), + 1 combined)', '≤ 51', '≤ 408', f'≈ {it:.1f} h'],
   ['Total (upper bound)', '≤ 551', '≤ 4 408', f'≈ {5 * jt + it:.0f} h ≈ {(5 * jt + it) / 24:.1f} days continuous']],
  [0.46, 0.14, 0.12, 0.28])
P('<b>Order:</b> N = 5 first (the reference size, and the one with an isolated comparison), then 3, 4, 6, 8. '
  'Larger N trials take longer (more vehicles to bring up); N = 8 is the slowest.')
P('<b>Launching</b> (in tmux, so a closed terminal does not stop it):')
C('tmux new -s opt5\n'
  'source /opt/ros/humble/setup.bash && source ~/uav_ws/install/setup.bash\n'
  'cd ~/Algorithm/sitl_code/try/optimizer\n'
  'python3 optimize.py run --n 5          # joint, 2 cycles x 5 blocks x 8\n'
  '#   detach: Ctrl-b d      re-attach: tmux attach -t opt5')
P('<b>Watching progress</b> from another terminal:')
C('python3 optimize.py show --n 5                   # history + incumbent vs defaults\n'
  'python3 campaign.py show runs/campaigns/opt/n5/<latest>   # trial by trial')
P('<b>Stopping and resuming.</b> Ctrl-C (once) stops all stacks cleanly. Running the same command again continues '
  'from the saved step; an interrupted batch re-flies only its unfinished trials. Do not change flight code or '
  '<font face="DVM">search_space.yaml</font> / <font face="DVM">optimize.yaml</font> mid-search — the candidate '
  'hashes and the comparison to the incumbent assume a fixed system and fixed evaluation set.')
P('<b>One N at a time.</b> Two searches at once would compete for the same 4-stack CPU budget and cause '
  'simulator starvation (invalid trials, retries). Queue them instead:')
C('for n in 3 4 6 8; do python3 optimize.py run --n $n || break; done')
P('<b>Isolated comparison</b> (after joint N=5):')
C('python3 optimize.py run --n 5 --mode isolated')

# ── 11 ───────────────────────────────────────────────────────────────────
S.append(CondPageBreak(110 * mm))
P('11. From runs to report: deliverables', h1)
T([['SPEC §7 deliverable', 'Comes from', 'Status'],
   ['Validation report (SPEC §6)', 'Unit tests, validation_v1 (80 trials), rework_check, smoke', 'Done — §8 of this document'],
   ['Per-N optimal parameters, all groups', 'state.json incumbent per N (optimize.py show)', 'After the searches'],
   ['Held-out validation of each optimum', 'New campaign: per-N optimum vs defaults on seed 2, other bearings, go1', 'After the searches'],
   ['Pareto front: capability vs resource vs recoverability (+ avoidance)', 'Pareto vector of every scored candidate, all N', 'After the searches'],
   ['Trend graphs: optimum of each parameter vs N', 'Incumbents per N', 'After the searches'],
   ['Joint vs isolated comparison', 'N = 5 joint vs isolated combined, both re-flown on held-out trials', 'After the searches'],
   ['Found-but-not-requested list', 'DECISIONS.md §7 list', 'Written; not tuned'],
   ['Collision rate vs N (reported, not optimized)', 'FLIGHT_FAIL causes per N from all trials', 'Continuous']],
  [0.34, 0.44, 0.22])
P('<b>Suggested report structure</b> that follows the work: (1) problem and constraints; (2) system and harness '
  '(Figures 1–2); (3) validation and bugs found (§8.1, Figure 8); (4) engagement rework and why it preceded tuning '
  '(§8.3, Figure 9); (5) optimizer method (Figures 3–6); (6) results per N, Pareto front, trends, joint vs isolated; '
  '(7) held-out validation; (8) findings and limitations (§12).')

# ── 12 ───────────────────────────────────────────────────────────────────
P('12. Caveats to state in the report', h1)
B(['<b>Collision noise.</b> Trials repeat closely under common random numbers except for swarm contacts: the same parameters scored 0.406 and 0.574 in the smoke test because one of 8 trials collided the second time (§9). Differences between candidates smaller than ≈ 0.1 should not be read as real without re-flying.',
   '<b>Small evaluation set.</b> 8 trials per candidate, one seed. The standard error is stored with every score; '
   'close candidates are not distinguishable, which is why the incumbent is re-measured and the optimum is '
   're-validated on held-out trials.',
   '<b>Search budget.</b> 8 candidates per block × 2 cycles is modest for up to 8 parameters in a block. The result is '
   '"a clearly better setting per N", not a proven global optimum.',
   '<b>Speed parity.</b> Drones and enemy share 10 m/s (frozen). A tail chase cannot close; success depends on '
   'geometry. If neutralization stays limited, that is a SPEC §2 finding, not a tuning failure.',
   '<b>Collisions vs N</b> are not optimized away by design (avoidance gains fixed). A rise with N is a result.',
   '<b>Enemy models</b> go3/go4 are simple, hand-written adversaries; go1 is held out. Results generalize to '
   'these types, not to all intruders.',
   '<b>Known open items:</b> wing positioning mostly ends by timeout rather than "in place"; risk_trail is now the '
   'dominant abort; one faker–faker contact at N=8; a rare drone that arms but never lifts (F-18, ~1 in 50 '
   'trials); a one-off startup overrun before arming in some trials (harmless to flight).'])

# ── appendix ─────────────────────────────────────────────────────────────
P('13. Appendix: file map', h1)
T([['File', 'What it is'],
   ['optimizer/SPEC.md', 'The task specification (frozen specs, variable groups, metrics, deliverables).'],
   ['optimizer/README.md · STATUS.md', 'Orientation; what is done and left.'],
   ['optimizer/WORKLOG.md · DECISIONS.md · RESULTS.md', 'Chronological log; decisions with reasons; final numbers.'],
   ['optimizer/optimize.py', 'Layer 3 driver (run / show).'],
   ['optimizer/search_space.yaml · optimize.yaml', 'Tunables and ranges; the 8-trial evaluation set.'],
   ['optimizer/campaign.py · run_isolated.sh · run_trial.sh', 'Layers 2 and 1.'],
   ['optimizer/trial_summary.py · metrics.py · cost.py · cost_weights.yaml', 'Verdicts, metrics, cost.'],
   ['optimizer/patches/', 'Every flight-code change as a patch, with backups and an index.'],
   ['optimizer/runs/campaigns/ · runs/optuna/', 'Raw trial output; Optuna databases and state files.'],
   ['code_swarm_go2.py, Neutralization_Behaviour.py, role_allocation.py, …', 'The flight code under test.'],
   ['code_enemy_go1/2/3/4.py · enemy_variants.py', 'The enemy types.']],
  [0.45, 0.55])


def deco(c, d):
    c.saveState()
    if d.page > 1:
        c.setFont('DV', 7.5); c.setFillColor(MUTE)
        c.drawString(18 * mm, 10 * mm, 'Outer-loop optimizer — explainer (2026-09-28)')
        c.drawRightString(A4[0] - 18 * mm, 10 * mm, str(d.page))
        c.setStrokeColor(RULE); c.setLineWidth(0.4); c.line(18 * mm, 13 * mm, A4[0] - 18 * mm, 13 * mm)
    c.restoreState()

out = os.path.join(HERE, 'optimizer_explainer.pdf')
doc = BaseDocTemplate(out, pagesize=A4, leftMargin=18 * mm, rightMargin=18 * mm, topMargin=16 * mm, bottomMargin=18 * mm,
                      title='Outer-loop optimizer — explainer', author='Outer-loop optimizer project')
doc.addPageTemplates([PageTemplate(id='p', frames=[Frame(doc.leftMargin, doc.bottomMargin, doc.width, doc.height, id='f')], onPage=deco)])
doc.build(S)
print(out)
