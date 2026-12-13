# Q&A prep: the questions an external is most likely to ask

Each answer is written to be said in under a minute. **Bold** = the one sentence to land.
"Backup N" = the backup slide in MTP_Presentation_v2.pptx to put up if they want detail.

---

## A. Logic questions (the dangerous ones)

### A1. "After a return, the swarm re-engages about a second later. Isn't that the flapping you said you fixed?"
**Partly, yes. The entry and exit tests on the leash measure different things.**
During a chase, risk_trail is how far each drone has moved since the chase started; before a chase, it is
how far the drones are off the patrol leg (cross-track). If the chase ran *along* the route, the drones
reach 100 m of displacement and abort, but their cross-track distance is small, so after the 1 s
confirmation the swarm may engage again. It is not the old tick-to-tick flapping (that came from the
confirm gate and single thresholds), but it is a slow cycle at the leash boundary.
The fix is to use one measure for both, or to require the swarm to get back onto the route before a new
chase is allowed. That is the first item of future work.
*Don't:* call the 1 s re-engagement "the passivity we wanted".

### A2. "Your introduction criticises an 'external brain'. Isn't one ROS 2 node deciding for all drones exactly that?"
**It's the swarm's own algorithm, and it's light enough to run on every drone. What we haven't shown is
that the copies agree when communication is imperfect.**
- What §1.1 criticises is a separate, powerful computer (a ground station) that the swarm depends on.
  Our decisions cost milliseconds (Hungarian on 4–8 drones), so nothing needs to be off board.
- In SITL it runs as one process for convenience. On hardware the same code would run on each drone:
  with identical shared state, every copy computes the identical answer (the assignment is
  deterministic), so this is "replicated centralised" decision-making, not a remote brain.
- The honest gap: that equivalence needs every drone to see the same state, which is exactly the
  perfect-communication assumption. With delays or drops the copies can disagree on roles. That is why
  CBBA (each drone bids, consensus resolves conflicts) is in future work.
*Concede:* "centralised in formulation, not in hardware" is the accurate phrase.

### A3. "Does the swarm actually use deviated pursuit in the final flights?"
**For the main and the wings, no. Wing blocking takes over from the start of the engagement. DP and the
feints only steer fakers, which exist from N = 5.**
DP was designed and studied (Chapter 6), and the reason it lost is on the slide: it places drones well
but cannot finish (the 168° heading jump). Consequence for tuning: at N = 4, eight of the 25 tuned
parameters (DP/PP switch ranges, both deviation angles, cut-off radius, staging gate, team-shrink
threshold) cannot change any command (Backup "tuned values"). That is part of why the search found a
flat surface. The report's Chapter 7 wording describes the design, not this detail; say so plainly.

### A4. "The intruder only runs when a drone is within 15 m, and your standoff is 20 m. Is the tactic tuned to the intruder?"
**The tactic uses only the intruder's observed position and velocity, but every intruder we tested
reacts at short range, so I can't claim it works against one that reacts from far away.**
The standoff is a searched parameter (12–35 m), not set to 15 m + margin by hand, and go3/go4 react
differently from go2 (nearest drone, lure-and-juke). The braking cap came from a real failure: drones
overshot to 13–15 m and the intruder bolted. A long-range-aware intruder is the obvious next test, and
the video intruder go5 (40 m awareness) was a first step, though not part of the evaluation.

### A5. "'Same top speed' — but go2 wanders at 3 m/s. Is the intruder really as fast as you?"
**Its top speed is the same, 10 m/s. It only uses it when it is threatened, which is what makes the
end-game an equal-speed chase.** Before that, the swarm can close freely; after it, pure pursuit can
never close (21 m gap), which is why geometry matters. Fair follow-up: an intruder that sprints all the
time would be harder. We didn't test one.

### A6. "Compared to what? Is 62% kill rate good?"
**Our comparison is against our own first complete version, not against a standard method. So I can say
the rework improved the system, not that it beats other approaches.**
Comparing against a standard method would mean flying, on the same 16 held-out scenarios, a swarm where
every drone does pure pursuit, or PN, or de Souza's DPP. We didn't do that. The cleanest evidence we have
is the 20 flights matched one-to-one before and after the rework (same scenario, seed, intruder): mean
cost 0.74 → 0.54, failed flights halved. The 26 → 50 kills is bigger, but the "before" set flew only go2
while the "after" set mixes all four intruders, including the easy go1.

### A7. "Your cost rewards enclosure — the thing your own tactic does. Isn't that circular?"
**Enclosure is in the cost because it predicts kills, and with only 8 trials per candidate, kill/no-kill
alone is too coarse to rank candidates. And we report kill rate separately, so no conclusion rests on the
cost alone.**
Data (Backup "collisions and enclosure"): over 4,465 engaged flights, intruder enclosed ≥ 30% of the
engaged time → 88% ended in a kill; never enclosed → 51%; Spearman ρ = 0.43.
Admit two things: (1) part of that link runs backwards (a caught intruder ends up surrounded);
(2) it is not monotonic: some kills need no enclosure at all (go1 never evades). So enclosure is a
good leading indicator, not the goal; the bias is that a tactic producing kills *without* enclosing
would be scored a little worse than it deserves.

### A8. "You tuned 25 parameters with 8 trials and one seed. Why should any tuned value mean anything?"
**Individually they mostly don't, and the held-out test is how we found that out.**
Only 1–4 parameters per N correlated with cost (≈1.25 expected by chance), the in-sample gains vanished
on held-out flights (all |t| < 2), and the N = 5 set over-fitted (16/16 kills in search, 9/16 held-out).
Plus, at N = 4, eight of the parameters can't act at all (A3). One in Fig 9.8 is flagged significant
(alpha_wing at N = 3) even though it can't act: a false positive of exactly the expected kind.
What survives: the reworked defaults sit on a broad, flat optimum; the search pushed the leash exit to
its maximum at every N (worth testing as a design change).

### A9. "Why call them 'optimal codes' if they aren't better than the defaults?"
**They're the final configurations of the search, flight-ready and fully reproducible. "Optimal" is
the optimizer's output, not a claim that they're the best swarm.** (Say it before they do.)

### A10. "Why does the kill rate plateau after N = 4?"
**Partly by construction: beyond four there is still one main and two wings; extra drones become fakers
or support.** What does keep rising is collisions (0.8% → 12.2% of flights from N = 3 to 8). Interference
is a hypothesis, not proven.

---

## B. Questions on the method

### B1. "Why 4 drones?"
Started from Chi et al. / MacNulty (wolf packs level off around four). Our data then backed it:
N = 4 and N = 5 tie for the lowest held-out cost (0.355 vs 0.357, no collisions); N = 3 lacks a second
wing; above five, collisions grow faster than kills. **Four holds; five as margin.**

### B2. "What is futility, exactly?"
F = 0.5·min(range from centroid / 100 m, 1) + 0.4·clip(0.5 − ġ/(2·c_ref), 0, 1), with ġ = how fast the
nearest drone's gap shrank over the last 2 s, c_ref = 2 m/s. **"Far away and not getting closer."**
Max 0.9, so an exit at 0.9 or above switches that abort off (the tuned N = 3, 5, 8 sets do this).
The old version used the intruder's heading, which assumed it flees the centroid, so it became a
hidden fixed 36 m range trigger. Measured progress assumes nothing about the intruder.

### B3. "Why black-box optimisation on the full stack instead of a fast model?"
A kinematic model found three wing-blocking bugs quickly but missed the fourth: the overshoot caused by
0.6 s of PX4 lag. **A model never gets to judge a design; it hides exactly the timing and lag effects
that broke the system.**

### B4. "Why block-coordinate search?"
A full 25-dimensional search is unaffordable (~6 min per candidate); tuning each block once ignores
coupling. Blocks were chosen along couplings; two cycles; candidate 0 re-flies the incumbent; a winner
must also win a confirmation flight (one collision moves an 8-trial mean by ~0.14).

### B5. "Why TPE?" / "How does TPE work?"
It models p(x | good) and p(x | bad) from past candidates and samples where their ratio is high
(equivalent to expected improvement). With 8 candidates per block, the first 4 are random, so about half
the search is random sampling. Say that before they do.

### B6. "Why Wilson intervals / paired t?"
Wilson: the normal approximation breaks for small n and rates near 0 or 1. Paired t: every configuration
flew the same 16 flights, so per-flight differences remove scenario difficulty; |t| ≥ 2 as a rough rule.

---

## C. Guidance and control

- **Pure-pursuit standoff, one line:** close in, the command is k_pp·d instead of v_max; steady state
  when k_pp·d = v_T → d* = v_T/k_pp. With k_pp = 2 and ρ_kill = 2.5 m, anything faster than 5 m/s is
  never finished.
- **Braking cap derivation:** reaction distance + braking distance must fit in the room left:
  v·τ + v²/(2a) = r − R → v = a(−τ + √(τ² + 2(r − R)/a)). τ = 0.6 s (measured PX4 lag), a = 3 m/s².
- **Intercept:** |r + v_e τ| = v_max τ → (|v_e|² − v_max²)τ² + 2(r·v_e)τ + |r|² = 0, smallest τ > 0;
  no root, or inside 5 m → pure pursuit.
- **Why not PN:** it outputs accelerations (we command velocity), its guarantee needs positive closing
  speed (not given at equal speed), and it is a shortest-path law, so several PN pursuers bunch up.
  Right for one fast interceptor (Rothe et al.).
- **De Souza's DPP:** our analogue of their α is the wing offset (30°), not the DP deviation δ = 0.35 rad.
  Don't quote their "good band" unless you have checked it in the paper.
- **Why rotate the velocity, not the heading:** multicopters can move sideways, so the yaw stays free for
  pointing the body-fixed camera.
- **PX4 offboard:** stream setpoints faster than 2 Hz before switching and keep streaming; ENU→NED for
  velocity swaps x/y and flips z; **the yaw rate needs the sign flip too.** Missing it is the bug we found
  (camera turned away from the target 92–94% of the time while cued).
- **Slew limit:** 8 m/s² × 0.1 s = 0.8 m/s per tick, so no mode/role switch hands PX4 an impossible jump.
- **Guard:** d_stop = 1.5 m + v_c²/(2·6 m/s²) + 0.3 s·v_c (margin + braking + reaction).

## D. Sensing

- **What is simulated vs not:** simulated: detection window, friend check, 1-then-2 camera cueing,
  real yaw in Gazebo, confirmation dwell. Not: LiDAR physics, noise/drop-outs, image and classifier,
  MAVLink signing, comms loss. **The decisions are real; their inputs are perfect.**
- **Intruder velocity:** an α–β filter (α 0.6, β 0.15, coasts 1 s) on the intruder position.
  (Not in the report. Have it ready.)
- **TF03:** 180 m on a 90%-reflective target, ~70 m on 10%, so the 100 m window is optimistic for a
  small dark drone.
- **MAVLink 2 signing:** authentication, not encryption: a 48-bit SHA-256-based signature over the
  message with a shared secret key and a timestamp, so forged or replayed messages are rejected.
- **Bird vs drone:** a classifier on the camera image, judged by false engagements vs time to confirm.
  Not built.
- **Several intruders:** multi-target tracking and data association. Not built.

## E. Calm answers to blunt remarks

- **"Your optimizer didn't improve anything."** It showed the reworked rules sit on a flat optimum, it
  exposed over-fitting, and it showed which parameters matter. Without the held-out test we would have
  reported a 15–43% gain that isn't real.
- **"The simulation is too ideal."** Yes, for sensing and communication. Said in the report. The yaw-sign
  bug shows what an ideal sensor can hide.
- **"Do the feints work?"** Untested. None of our intruders reads the swarm as a whole.
- **"Small samples."** 16 flights per held-out row, ±20 points on a kill rate; that's why we pooled and
  used paired tests, and why I don't claim per-N kill-rate differences.
- **"Why not reinforcement learning?"** Interpretable, traceable rules; no training data; every behaviour
  can be debugged from the log. RL is a fair future comparison.

## F. Things to say first, before they're asked

1. The leash's entry and exit measures differ (A1). It's in future work.
2. In the final code, main and wings always fly wing blocking (A3).
3. The 26 → 50 comparison mixes intruder types; the matched 0.74 → 0.54 is the clean one (A6).
4. "Optimal" codes ≠ best possible swarm (A9).

---

# G. Every equation in the report (numbered as in the report)

For each one: what it says, where it comes from, where it lives in the code, and the question to expect.
"Own" means it was written for this project; it has no outside source.
Code paths are relative to `sitl_code/optimal_4_run/` unless stated (`Low Fidelity Mission/` for Chapter 3).

### Eq. (3.1): point-mass model with linear drag
ṗᵢ = vᵢ,  v̇ᵢ = aᵢ − λvᵢ,  ‖aᵢ‖ ≤ a_max,  ‖vᵢ‖ ≤ v_max, stepped with explicit Euler at Δt = 0.05 s.
- **Meaning:** each vehicle is a point; you command an acceleration, and drag λv bleeds speed off, so with no
  command it coasts to a stop. Without the speed clip it would settle at a terminal speed a_max/λ.
- **Source:** Chi et al. [5], who use the same model for their wolf-pack swarm.
- **Code:** `code1.py` `drone_dynamics_fcn` (λ = 0.30), `code2b.py` (λ = 0.35).
- **Expect:** "Why drag?" It damps the motion, which keeps explicit Euler stable at this step size, and it is the
  model of the paper being reproduced. "Why Euler?" Δt = 0.05 s is tiny compared with the motion (speeds of 1–5 m/s),
  so the integration error is negligible for an illustration.

### Eq. (3.2): low-fidelity leash
risk_trail = clip((d_max − 15)/35, 0, 1), d_max = largest distance of any drone from the **current patrol leg**.
- **Meaning:** free roaming within 15 m of the leg, leash fully stretched at 50 m. Thresholds: ≥ 0.5 → two hunt,
  one anchor, one comms relay; ≥ 0.85 (44.75 m) → everyone returns.
- **Source:** own.  **Code:** `code2b.py` / `codeD1.py` `swarm_form`.
- **Expect:** "How is it different from the final one?" Final (Eq. 7.3) measures from where each drone was when the
  chase started, and the band is 15–100 m.

### Eq. (4.1): avoidance layer (short-range repulsion)
uᵢ = sat(uᵢ^beh + Σ_{dᵢⱼ<ρₛ} kₛ(ρₛ − dᵢⱼ) r̂ᵢⱼ + Σ_{dᵢₒ<ρₒ} kₒ(ρₒ − dᵢₒ) r̂ᵢₒ, v_max),  ρₛ = 3 m, kₛ = 2 s⁻¹, ρₒ = 4 m, kₒ = 5 s⁻¹.
- **Meaning:** a push away from every teammate closer than 3 m, growing linearly from 0 at 3 m (at 1 m it is 4 m/s).
  It is added to whatever the behaviour asked for, then the sum is capped at 10 m/s.
- **Source:** own implementation of the standard artificial-potential idea: it is the gradient of a quadratic
  potential that is zero outside ρ. (The report doesn't cite a source for it; Khatib's potential fields are the
  classic reference if asked.)
- **Code:** `code_swarm_go2.py` (around line 674, `rep_gain_drone`). There are no obstacles in the simulation, so the
  obstacle term never fires.
- **Expect:** "Weak point?" The repulsion is added before the saturation, so when the behaviour already asks for full
  speed toward a teammate, part of the push is clipped away. That is why the closing-speed guard (Eq. 7.5) was added.

### Eq. (5.1): detection indicator
𝟙_det(i) = 𝟙[ρ_min < ‖pᵢ − p̂ₑ‖ < ρ_max],  D = Σᵢ 𝟙_det(i),  ρ_min = 0.5 m, ρ_max = 100 m.
- **Meaning:** drone i "sees" the intruder if it is neither inside the blind zone nor beyond sensor range; D counts
  how many drones see it.
- **Source:** own (ρ_max from the TF03 datasheet [12]).
- **Code: careful.** In the final code the 100 m limit is **not enforced**. The intruder position arrives at any range
  (`enemy_cb`), and the count that starts cueing and confirmation uses the **engage range**
  (`rho_det_min < dist < rho_engage`, i.e. 80 m by default, 75.3 m at N = 4, 68.9 m at N = 5). `rho_det_max` is
  only used to size the DP cut-off ring. The report's §5.3 ("we model the detection window and its 100 m limit") and
  §8.1/§10.1 ("detected on entering the 100 m sensor window") overstate this.
- **Expect:** "How is the 100 m window simulated?" Answer: "In the final code, the effective window is the engage
  range: cueing and confirmation start there. The intruder's track is available at all ranges, which is part of the
  'perfect sensing' assumption; 100 m is also the default range at which the swarm gives up."

### Eq. (5.2): camera yaw command
ψ_cmd,j = wrap(atan2((pₜ − pⱼ)_y, (pₜ − pⱼ)_x) − φ_cam,j),  φ_cam,j = 2πj/N.
- **Meaning:** the bearing to the target, minus the angle at which drone j's camera is mounted on its body. The
  mounting angles are spread round the circle so that, together, the swarm looks everywhere.
- **Source:** own geometry.  **Code:** `camera_cueing.py` `required_yaw`.
- **Expect:** "Why wrap?" Angles are periodic; without wrapping to [−π, π] a 350° error would make the drone turn the
  long way round instead of −10°.

### Eq. (5.3): yaw-rate law
ψ̇_cmd = clip(k_ψ · wrap(ψ_cmd − ψ), ±ω_max),  k_ψ = 1.5 s⁻¹, ω_max = 30°/s.
- **Meaning:** a saturated proportional controller. Small errors close with a time constant 1/k_ψ ≈ 0.67 s; above
  30/1.5 = 20° of error it turns at the full 30°/s, so a 180° turn takes about 6 s.
- **Source:** own (standard P control with rate saturation).  **Code:** `camera_cueing.py` `yaw_rate_command`.
- **Expect:** the sign trap. PX4 wants the yaw rate in NED (clockwise positive); ours is ENU, so it must be negated.
  Missing that flip made the error dynamics ė = +k_ψ e (unstable), and the camera faced away from the target
  92–94% of the time while cued. Tuned at N = 4: k_ψ = 0.75, ω_max = 21.2°/s, so 180° takes about 8.5 s.

### Eq. (5.4): one, then two cameras; then confirmed
n_cue(k) = 1 for k < T/2, min(2, N) for T/2 ≤ k < T;  confirmed(k) = 𝟙[k ≥ T],  T = 10 ticks (1 s); k resets when D = 0.
- **Meaning:** one LiDAR blip must not pull the swarm off its mission, so the contact must persist for a second; a
  second camera joins after half a second.
- **Source:** own, the same idea as "M-of-N" track confirmation in radar.
- **Code:** `code_swarm_go2.py`, `_cue_ticks_elapsed` / `_confirm_ticks_elapsed` (only updated while patrolling).
- **Expect:** "In SITL there is no image. What does confirmation mean?" Answer: only the dwell timer; the cameras
  really yaw in Gazebo, but nothing is classified.

### Eq. (5.5): who gets to look
Jⱼ = |Δψⱼ| + 0.1·dⱼ + 5·𝟙[occludedⱼ].
- **Meaning:** prefer the drone that needs the smallest turn, then the nearer one; occluded if a teammate sits within
  1.5 m of the line of sight. The units mix radians and metres: 0.1 per metre means 10 m of distance counts like
  1 rad (57°) of turning, and 5 for occlusion is effectively a veto.
- **Source:** own weights.  **Code:** `camera_cueing.py` `selection_cost`, `line_of_sight_blocked`.

### Eq. (6.1): pure pursuit
uᵢ = sat(k_pp(p̂ₑ − pᵢ), v_max),  k_pp = 2 s⁻¹.
- **Source:** Shneydor [9].  **Code:** `PP_FF.py` `f_pure_pursuit`.
- **Standoff derivation (one line):** close in, the command is k_pp·d (below v_max). In steady state the pursuer's
  speed equals the target's: k_pp·d* = v_T, so d* = v_T/k_pp. With k_pp = 2, a target faster than 5 m/s keeps
  d* > 2.5 m, so it is never "killed".

### Eq. (6.2): deviated-pursuit kinematics
ṙ = v_T cos α_T − v_P cos α₀,  r λ̇ = v_T sin α_T − v_P sin α₀.
- **Meaning:** r = range, λ = line-of-sight (LOS) angle, α_T = target's heading relative to the LOS, α₀ = the
  pursuer's fixed offset from the LOS. The first equation is the relative velocity along the LOS (closing rate); the
  second is the part across it (how fast the LOS rotates).
- **Source:** Shneydor [9].  **Code:** not in code (analysis only).
- **Expect:** "When does it close?" On a stationary target (v_T = 0), ṙ = −v_P cos α₀ < 0 only if |α₀| < 90°.
  If v_T ≥ v_P there is no guarantee.

### Eq. (6.3): cut-off points
cᵢ = p̂ₑ + r_c[cos(ψₑ + sᵢαᵢ), sin(ψₑ + sᵢαᵢ)],  r_c = clip(0.15 ρ_max, 4, 12) = 12 m.
- **Meaning:** each attacker gets its own spot on a 12 m ring around the intruder, rotated from the intruder's
  heading ψₑ by its role angle (main 0°, wing 30°, faker 65°) to its own flank (sᵢ = ±1).
- **Source:** own.  **Code:** `Deviated_Pursuit.py` `assign_cutoff_bearings`; radius in
  `Neutralization_Behaviour.py` line ~489.
- **Expect:** 0.15 × 100 = 15 m is already clipped to 12 m, so the tuned `cutoff_radius_scale` does nothing above
  0.12, and in the final code only fakers use cut-off points (see A3).

### Eq. (6.4): DP law with the direct-run switch
uᵢ = v_max[cos θᵢ, sin θᵢ],  θᵢ = ∠(cᵢ − pᵢ) + δ while ‖cᵢ − pᵢ‖ ≥ ρ_kill, else θᵢ = ∠(p̂ₑ − pᵢ);  δ = 0.35 rad (≈ 20°).
- **Meaning:** fly at full speed toward your cut-off point, deviated by δ; once on the spot, run straight at the
  intruder.
- **Source:** own, after Shneydor's deviated pursuit.  **Code:** `Deviated_Pursuit.py` `f_intercept_deviated`.
- **Expect:** "Why the 168° jump?" The switch compares the distance to a **moving** point; when it crosses ρ_kill the
  aim flips between "spot + δ" and "the intruder", which can point in nearly opposite directions. It flips back
  each time the spot moves away again. The slew limit (0.8 m/s per tick) smooths what PX4 receives.

### Eq. (6.5): de Souza's deviated pure pursuit (DPP)
f_ψᵢ = −K_p(ψᵢ − λᵢT + α Σⱼ δᵢⱼ),  δᵢⱼ = sign((rᵢⱼ × rᵢT)_z).
- **Meaning:** each drone steers its yaw toward the target's bearing λᵢT, plus α for every neighbour on one side of
  its LOS and −α for every neighbour on the other (the sign of the z cross product says which side). The middle
  drone's offsets cancel, so it runs straight in (the "centre"); edge drones are pushed outward and become wings.
- **Source:** de Souza et al. [7].
- **Code:** not implemented as written. Our adaptation (`PP_FF.py` `feint_lioness`) rotates the **velocity**
  command instead of the yaw: u = sat(k_pp R(sᵢαᵢ)(p̂ₑ − pᵢ), v_max), so the yaw stays free for the camera.
- **Expect:** "What corresponds to their α?" Our wing offset α_wing (30°), not δ.

### Eq. (6.6): wavy feint (bee)
p_aim = p̂ₑ + Aᵢ sin(ωᵢt + φᵢ) n̂,  uᵢ = sat(k_pp(p_aim − pᵢ), v_max).
- **Values:** n̂ = normal to the LOS; Aᵢ ∈ [0, 5] m, drawn once per drone from a fixed seed (so it doesn't jump);
  ωᵢ = 0.5 + 0.15i rad/s, capped so Aᵢωᵢ ≤ 0.3 v_max (the aim point never slides faster than 3 m/s sideways, so
  ~70% of the speed is left for closing); φᵢ = 2πi/N, so the wiggles of different drones cancel on average.
- **Source:** own, inspired by the bee waggle run.  **Code:** `PP_FF.py` `feint_wavy`.

### Eq. (6.7): fake return (wolf)
uᵢ = −0.5 v_max r̂ᵢT while ((t + T_c·i/N) mod T_c) < 0.35 T_c, otherwise pure pursuit;  T_c = 6 s.
- **Meaning:** for 2.1 s of every 6 s the faker backs off at half speed, then snaps back; the cycles are staggered
  by drone index so they don't all "give up" together. Never inside ρ_kill.
- **Source:** own, after the wolves' attack-and-retreat (MacNulty [6]) and Chi et al.'s attack-individual
  action [5].  **Code:** `PP_FF.py` `feint_return`.

### Eq. (6.8): wing-blocking stations (lioness)
βₖ = ∠(p_main − c) + 2πk/m,  sₖ = c + R[cos βₖ, sin βₖ],  k = 1..m−1,  c = p̂ₑ + 1.5 vₑ,  R = 20 m.
- **Meaning:** centre the ring on where the intruder will be in 1.5 s; the main keeps its own bearing, the m−1 wings
  take the other evenly spaced bearings (one wing → opposite side; two wings → ±120°).
- **Why even spacing:** m points on a circle always leave some gap ≥ 2π/m, with equality only when evenly spaced,
  so even spacing minimises the largest escape gap.
- **Source:** own (evolved from the lioness formation of Stander [8] / de Souza [7]).
- **Code:** `Neutralization_Behaviour.py` `_block_guidance`; lead point `cordon_formation.predicted_intercept_point`.
  Wings keep their station unless a swap saves more than 30°, and travel tangent-then-arc outside the circle.

### Eq. (6.9): inward braking cap
v_in ≤ a_b(−τ + √(τ² + 2(r − R)/a_b)),  τ = 0.6 s, a_b = 3 m/s².
- **Derivation:** the distance covered during the lag plus the braking distance must fit in the room left:
  vτ + v²/(2a_b) = r − R. Solve the quadratic v²/(2a_b) + τv − (r − R) = 0 for the positive root.
- **Why:** drones arriving at full speed overshot the 20 m ring to 13–15 m (the station gain only brakes within
  ~7 m, plus 0.6 s of PX4 lag), which set the intruder running before the ring formed. Found only in SITL; the
  kinematic model had no lag.
- **Source:** own.  **Code:** end of `_block_guidance`. τ is the measured PX4 lag (fixed); a_b is
  `block_brake_accel` (tuned to 1.56 at N = 4).

### Eq. (6.10): intercept course
(‖vₑ‖² − v_max²)τ² + 2(r·vₑ)τ + ‖r‖² = 0,  r = p̂ₑ − pᵢ; take the smallest τ > 0.
- **Derivation:** we want the point where I (flying straight at v_max) and the intruder (holding its velocity) arrive
  together: ‖r + vₑτ‖ = v_max τ. Square both sides and collect the powers of τ.
- **Key insight to say:** at equal speed the τ² term vanishes and τ = −‖r‖²/(2 r·vₑ), which is positive only if
  r·vₑ < 0, i.e. the intruder is moving toward my side. Against an equal-speed intruder running straight away from
  me there is no solution; I can never catch it from behind. That is the mathematical reason the wings must be
  ahead or to the side, which is what blocking provides. No root, or inside 5 m → pure pursuit.
- **Source:** standard collision-course geometry (Zarchan [10] covers it).  **Code:** `_intercept_cmd`.

### Eq. (7.1): virtual-structure patrol
uᵢ = v_lead + k_f(c + o_π(i) − pᵢ),  v_lead = sat(1.5(g − c), 0.8 v_max),  k_f = 1 s⁻¹.
- **Meaning:** everyone moves with the ring (v_lead), plus a correction toward their own slot. c = swarm centroid,
  o = slot offsets of a regular N-gon, π = which drone has which slot, g = goal point on the current leg (the
  centroid's projection on the leg pushed ahead by 75% of the distance to the next waypoint, at least 5 m).
- **Why the centroid follows v_lead:** average the equation over all drones: mean(u) = v_lead + k_f(c + mean(o) −
  mean(p)) = v_lead, because mean(o) = 0 and mean(p) = c.
- **Why the paths never cross:** slots are assigned by minimum total distance (Hungarian). If two paths crossed,
  swapping their endpoints would shorten the total (triangle inequality), contradicting minimality.
- **Source:** the virtual-structure idea from formation control (Lewis & Tan; not cited in the report).
- **Code:** `patrol_behaviour.py` `_patrol_virtual_structure`. Tuned at N = 4: 0.92 v_max and k_f = 0.82.

### Eq. (7.2): ring radius
R(N) = max(5 m, s_min / (2 sin(π/N))),  s_min = 6 m = 2ρ_safe.
- **Meaning:** the side (chord) of a regular N-gon of radius R is 2R sin(π/N); set it to s_min so neighbours stay
  6 m apart. Gives 5.0, 5.0, 5.1, 6.0, 7.8 m for N = 3, 4, 5, 6, 8.
- **Source:** own (geometry).  **Code:** `swarm_config.py` `formation_radius`.

### Eq. (7.3): risk_trail (final)
risk_trail = clip((d_max − 15)/85, 0, 1), d_max = largest distance of any drone from **its own position when the chase
started**. 0.85 = 87.25 m; 0.5 = 57.5 m.
- **Source:** own.  **Code:** `Neutralization_Behaviour.py` `swarm_form`.
- **Known flaw (A1):** before a chase (the entry test), the same function returns the cross-track distance from the
  patrol leg, so entry and exit compare different quantities.

### Eq. (7.4): futility
F = 0.5 min(‖p̂ₑ − p̄‖/100 m, 1) + 0.4 clip(0.5 − ġ/(2c_ref), 0, 1) + w₃Θ₃D,  c_ref = 2 m/s, w₃ = 0.
- **Meaning:** "far away" + "not getting closer". ġ = how fast the gap between the intruder and its nearest drone
  shrank over the last 2 s: closing at 2 m/s → progress term 0; constant → 0.5; opening at 2 m/s → 1. Until 2 s
  of history exist, the progress term is 0.5. Maximum F = 0.5 + 0.4 = 0.9.
- **Source:** own.  **Code:** `futility_cal`.
- **Worked numbers:** intruder 75 m from the centroid with the gap constant: 0.375 + 0.2 = 0.575. Gap opening at
  c_ref with intruder 60 m away: 0.3 + 0.4 = 0.70.

### Eq. (7.5): closing-speed guard
d_stop = 1.5 m + v_c²/(2·6 m/s²) + 0.3 s·v_c.
- **Meaning:** margin + braking distance at 6 m/s² + reaction distance over 0.3 s. Example: v_c = 7 m/s →
  1.5 + 4.08 + 2.1 = 7.7 m. Only while a pair is inside d_stop **and** closing does the guard remove each drone's
  command component toward the other; passing sideways is left alone.
- **Source:** own (basic kinematics).  **Code:** `code_swarm_go2.py`, the guard block after the slew limit
  (`guard_d_min`, `guard_a_brake`, `guard_tau`).

### Algorithms 3.1, 3.2, 7.1
Pseudo-code of one tick of `code1.py`, `code2b.py`/`codeD1.py` and the final swarm node (`code_swarm_go2.py`
`control_loop`). They are summaries written for the report, not code listings.

---

# H. Every figure in the report (numbered as in the report)

**How the figures were made, in general.** There are four kinds:
1. **Plots of real SITL data:** produced by Python scripts that read the recorded trial files (Gazebo ground truth,
   node logs, trial summaries). These are evidence.
2. **Plots that call the flight-code functions** in a simple kinematic simulator (velocity follows the command with
   a 0.6 s first-order lag, 0.1 s step). These **illustrate** a law; they are not evidence of performance.
3. **Plots of a formula** (no simulation at all).
4. **Diagrams:** drawn by hand in TikZ inside the LaTeX source, or written as Graphviz `.dot` files and rendered
   with `dot`. No data.

Script locations:
- `Low Fidelity Mission/report_plots/`: `run_code1.py`, `run_code2.py`, `plot_lowfi.py`
- `sitl_code/try/report_plots/guidance_plots.py`
- `sitl_code/try/optimizer/docs/explainer/fig/`: `charts.py` and the `.dot` files
- `sitl_code/try/optimizer/analyze_phase4.py`
- `sitl_code/try/optimizer/results/report_plots/results_plots.py`

| Fig. | Kind | Made by |
|---|---|---|
| 3.1, 3.2 | low-fi simulation logs | `run_code1.py` / `run_code2.py` → `plot_lowfi.py` |
| 4.1, 5.1, 7.1, 7.3, 7.4, 7.5 | TikZ diagram | LaTeX source of each chapter |
| 6.1–6.5 | flight code in kinematic sim | `guidance_plots.py` §1–5 |
| 7.2 | formula plot | `guidance_plots.py` §6 |
| 7.6, 9.1 | SITL results, numbers typed in | `charts.py` §2, §1 |
| 8.1, 8.2, 8.4, 8.5, 8.6 | Graphviz diagram | `arch/trial/cost/search/isolated.dot` |
| 8.3 | drawn map | `charts.py` §3 |
| 9.2, 9.6–9.11 | SITL data | `results_plots.py` |
| 9.3, 9.4, 9.5 | SITL data | `analyze_phase4.py` |

### Fig. 3.1: First iteration diverging from its start
- **How:** `run_code1.py` imports the functions of `code1.py` unchanged and repeats its main loop without the
  animation, for 80 s and for 400 s, saving positions to `.npz`. `plot_lowfi.py` draws (a) the paths of the four
  drones and the intruder over the first 80 s, with the intruder's waypoints; (b) over 400 s, the distance of the
  swarm centroid from its starting point (black) and the distance of the farthest drone from the intruder (red), with
  the 5 m success line.
- **Read:** the centroid wanders up to 148 m with nothing pulling it back; the farthest drone never gets inside 5 m.

### Fig. 3.2: codeD1, seed 1: giving up and returning
- **How:** `run_code2.py` re-runs `codeD1.py` headless with a fixed random seed (so the run is repeatable) for 400 s
  and logs positions, roles and risk_trail. `plot_lowfi.py` `runplot()`: (a) patrol loop (dashed), drone paths,
  intruder (red), and the centroid drawn thick orange while any drone is not in transit (engaged); (b) risk_trail
  over time with the 0.5 and 0.85 lines, and the number of hunting drones on a second axis.
- **Read:** two engagements; risk_trail peaks at 0.91, past 0.85, and the swarm returns to its loop.

### Fig. 4.1: First SITL attempt: processes and modules
- **How:** TikZ, drawn by hand in `ChapterSITL.tex`. Layout follows PX4's multi-vehicle SITL setup [16]: one Gazebo
  world, one PX4 process per vehicle, one Micro XRCE-DDS agent bridging to ROS 2, our two nodes, and the modules the
  swarm node imports.

### Fig. 5.1: Yawing a fixed camera onto a bearing
- **How:** TikZ, drawn by hand in `ChapterSensors.tex`. Shows the geometry of Eq. (5.2): the bearing to the target,
  the camera's mounting offset φ_cam,j, and the resulting yaw command.

### Fig. 6.1: Pure pursuit against a straight-flying target
- **How:** `guidance_plots.py` §1. The real `PP_FF.f_pure_pursuit` produces the command; the pursuer starts at the
  origin, the target 30 m away flying straight up at 0.3, 0.8 and 1.0 times 10 m/s; the pursuer's velocity follows
  the command with the 0.6 s lag. (a) paths; (b) range over time, with the 2.5 m kill line.
- **Read:** slow target caught in < 4 s; 0.8 stops ~4 m short (the d* = v_T/k_pp standoff); 1.0 settles at ~21 m.

### Fig. 6.2: Deviated pursuit paths for several offsets
- **How:** §2. A stationary target 40 m ahead; the command is `PP_FF.feint_lioness` (pure pursuit rotated by a fixed
  offset α₀ = 0°, 15°, 30°, 65°, both signs), same lag model.
- **Read:** small offsets curve in and catch; at 65° with the lag and the speed cap, the drone circles the target.

### Fig. 6.3: DP cut-off points and the terminal heading jump
- **How:** §3. Intruder at the origin moving at (6, 2) m/s; three attackers whose roles come from the real
  `assign_attacker_subroles`; cut-off points from the real `assign_cutoff_bearings` with r_c = 12 m. (a) attackers,
  their cut-off points (×) and the 12 m ring. (b) One wing flies the real `interception_dp` toward its moving
  cut-off point; the plot is its commanded heading each tick. The "168°" is the largest wrapped change between
  consecutive ticks, computed by the script.

### Fig. 6.4: Wavy and fake-return feints
- **How:** §4. Target starts 60 m away moving at 3 m/s; drones with index 2 and 3 (N = 5) fly the real `feint_wavy`
  (a) and `feint_return` (b); legend gives the time each catches the target.
- **Read:** the wiggle costs little (≈7 s); the fake return costs a lot (15–20 s), so only fakers use it.

### Fig. 6.5: Wing blocking: positioning, closing, braking
- **How:** §5. The real `_block_guidance` runs for a main and two wings against an intruder drifting at about
  2 m/s, with the lag model. (a) solid = positioning phase, dashed = after the switch to closing; dotted circle = the
  20 m standoff at the moment of the switch. (b) A formula plot of Eq. (6.9) with a_b = 3 m/s², τ = 0.6 s,
  R = 20 m, capped at 10 m/s.

### Fig. 7.1: Layered structure of the swarm controller
- **How:** TikZ, by hand (`ChapterAlgorithm.tex`). Sensing → L0 perception → L1 engagement → L2 roles → L3
  guidance → L4 safety → publish; the dashed "patrol" path skips L2–L3.

### Fig. 7.2: Futility and risk_trail as used
- **How:** `guidance_plots.py` §6, formula plots only. (a) Eq. (7.4) against the intruder's range for a nearest gap
  closing at +2, 0 and −2 m/s, with the 0.7 / 0.8 lines. (b) Eq. (7.3): the old 15–60 m band (dashed) and the
  current 15–100 m band, with the 0.5 and 0.85 lines.

### Fig. 7.3: Mode logic with its dead-bands
- **How:** TikZ, by hand. The two states and the entry/exit conditions with default thresholds.

### Fig. 7.4 / 7.5: Final algorithm: detection stage / engagement stage
- **How:** TikZ flowcharts, by hand. Dashed boxes = parts not yet decided (filtering, classifier).
- **Caveats:** the "MAVLink 2 signed peer state" box is design, not simulated. The DP/PP branch describes the
  design; in the final code the main and wings fly wing blocking in both modes (A3).

### Fig. 7.6: Baseline at default parameters, 80 trials
- **How:** `charts.py` §2. The numbers (mean cost ± SE, trials with a swarm contact, kills, per N) are **typed in**
  from the summary of the `validation_v1` campaign (80 real SITL trials, 16 per N, flown before the rework); the
  script only draws them.

### Fig. 8.1: Software layers of the optimizer
- **How:** Graphviz, `arch.dot`, written by hand and rendered with `dot`. Search layer (`optimize.py`, Optuna TPE),
  campaign layer (`campaign.py`, 4 isolated simulator stacks), trial layer (`run_isolated.sh` → `run_trial.sh`),
  and offline scoring (`trial_summary.py`, `metrics.py`, `cost.py`).

### Fig. 8.2: Lifecycle of one trial
- **How:** Graphviz, `trial.dot`. Validate parameters → check no stray processes → bring up the agent, Gazebo and
  N+1 PX4 → check spawn poses against Gazebo → fly up to 90 s → tear down → verdict
  (OK / FLIGHT_FAIL / retried simulator faults).

### Fig. 8.3: The eight evaluation trials
- **How:** `charts.py` §3, a drawn map: eight bearings on the 110 m ring around the swarm's start, coloured by
  intruder type (go2 at 0/90/180/270°, go3 at 45/225°, go4 at 135/315°), with the 100 m sensor circle.

### Fig. 8.4: Structure of the cost
- **How:** Graphviz, `cost.dot`. Mirrors `cost.py` / `cost_weights.yaml`: five groups (capability 0.4, quality 0.2,
  avoidance 0.2, recoverability 0.1, resource 0.1) and their terms; FLIGHT_FAIL = 1.5.

### Fig. 8.5 / 8.6: Joint mode / isolated mode
- **How:** Graphviz, `search.dot` / `isolated.dot`. The block-coordinate loop with the incumbent re-flight and
  confirmation flight; the comparison run where each block is tuned once from the defaults and the five winners are
  combined.

### Fig. 9.1: Engagement rework check, 32 trials
- **How:** `charts.py` §1. Numbers **typed in** from the `rework_check` campaign table (32 real SITL trials: N = 5
  and 8 × 8 bearings × {cordon wings, wing blocking}; the baseline bars are the same scenarios from `validation_v1`).
  Four panels: kills, median engage→kill, enclosed fraction, trials with a swarm contact.

### Fig. 9.2: Kill rate and time to kill against N
- **How:** `results_plots.py` Part 1a. (a) Four series per N:
  - **before rework:** `validation_v1` kills, typed in
  - **reworked defaults** and **tuned:** read from the held-out `validation.csv`
  - **all search flights:** counted from the campaign manifests (latest attempt of each trial, OK or FLIGHT_FAIL)

  Error bars are 95% Wilson intervals, computed in the script. (b) Median engage-to-kill time over the search
  flights that ended in a kill.

### Fig. 9.3: Incumbent cost after each search step
- **How:** `analyze_phase4.py` `progress()`. For each N, reads the search state file (`n*_joint_state.json`) and plots,
  after every block, the adopted winner's cost, or the incumbent's fresh re-measurement if nothing was adopted.
  These are search-scenario costs, not held-out.

### Fig. 9.4: Held-out cost, defaults against tuned
- **How:** `analyze_phase4.py` `validation()`. Every held-out trial is re-scored with `cost.py`; the plot is the
  mean ± standard error per configuration and N (16 flights each).

### Fig. 9.5: Collisions against swarm size, all search flights
- **How:** `analyze_phase4.py` `collisions()`. Left: share of scored search trials that ended in FLIGHT_FAIL. Right:
  contact episodes per 100 trials, split by whether the swarm was patrolling or engaged (from each
  `trial_result.json`). Separations come from Gazebo ground truth.

### Figs. 9.6–9.9: Tuned values by block
- **How:** `results_plots.py` Part 1b. One small panel per parameter, spanning its search range from
  `search_space.yaml`; one dot per N at the final incumbent value; dashed line = default. A dot is filled if
  `identification.csv` marks it identified: `analyze_phase4.py` computed the Spearman rank correlation between
  the parameter's value and the candidate's cost over every candidate of the block studies that held it (both
  cycles), and called it identified if p < 0.05.
- **Caveat:** about 1.25 of 25 parameters per N are expected to pass by chance. alpha_wing at N = 3 is filled even
  though it cannot act (A8).

### Figs. 9.10 / 9.11: N = 4 / N = 5 optimal code: three flights
- **How:** `results_plots.py` Part 2.
  - **Trial selection:** finds every optimizer trial whose parameters exactly equal the packaged tuned set, and
    takes one flight of each recording scenario.
  - **Paths:** drawn from Gazebo's ground-truth file (`groundtruth.csv`, east/north per model) up to the kill.
  - **Events:** engage, return (with its cause) and kill are parsed from `swarm_node.log`. At each event time the
    script marks the swarm centroid (orange = engage, blue = return, red star = kill).
  - **Panel titles:** event times in seconds after the node's first log line.

---

# I. Report statements to be careful with (found while checking the equations)

1. **The 100 m detection window (§5.1, §5.3, §8.1, §10.1).** Not enforced in the final code: the track is available at
   any range, and cueing/confirmation start at the engage range (80 m default). See Eq. 5.1 above.
2. **DP → PP for all attackers (§7.3, §7.4, Alg. 7.1, Fig. 7.5).** In the final code, main + wings fly wing blocking
   throughout (A3).
3. **risk_trail entry vs exit (§7.3).** Different quantities (A1).
4. **cutoff_radius_scale.** Clipped, so inert above 0.12 (Eq. 6.3).
