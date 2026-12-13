OPTIMAL N=5 RUN -- ONE GO (a single command starts everything)
===============================================================================
launch_all.sh does exactly what the optimizer harness did for every trial
(agent -> 6 PX4s + Gazebo -> wait for real telemetry -> settle 8 s -> swarm
and enemy nodes together), except it SHOWS the Gazebo GUI and never stops by
itself. Ctrl-C shuts everything down cleanly. No QGroundControl needed (or allowed). For the terminal-by-terminal
version see README_manual.txt.

-------------------------------------------------------------------------------
RECORDING
-------------------------------------------------------------------------------
Terminal 1
cd ~/Algorithm/sitl_code/optimal_5_run
./launch_all.sh rec1_kill_go2            recording 1: neutralization, enemy_2
./launch_all.sh rec2_returns_go2         recording 2: engage/return cycles, enemy_2
./launch_all.sh rec3_go3                 recording 3: mission vs enemy_3
./launch_all.sh rec4_showcase_go5        recording 4: the video enemy go5 (see THE VIDEO ENEMY)

   add  --unseeded  for a truly random enemy (different every run; see
   RANDOMNESS below), e.g.
./launch_all.sh rec1_kill_go2 --view --unseeded

   add  --view  for the RViz2 live 3-D view (recommended for recording,
   see LIVE VIEW below), e.g.
./launch_all.sh rec1_kill_go2 --view

   Do NOT run QGroundControl alongside (the launcher refuses --qgc): with
   6 simulated vehicles it starves the simulator and the drones tumble and
   spin instead of flying (reproduced 2026-10-07; optimizer WORKLOG §44).

   ./launch_all.sh  with no name lists all scenarios (incl. the backups).

What you will see in the terminal:
   [1/4]..[3/4]  start-up (~40-60 s). The Gazebo window opens during [2/4].
   "settling 8s ... start your screen recording now"  <- start recording here
   [4/4]  nodes start; from then on only the key events are printed:
          airborne / Engaging / Disengaged (= return) / ENEMY NEUTRALIZED
   Ctrl-C when you have what you need -> "-- shutting down --" ... "all clean."

Run one at a time: the script refuses to start if anything from a previous
run is still alive and prints the pkill line to clear it:

pkill -f '[p]x4_sitl_default/bin/px4|[g]z sim|[M]icroXRCEAgent|[c]ode_swarm_go2|[c]ode_enemy_go[0-9]'

Logs of every run: logs/<date>_<scenario>/ (swarm_node.log, enemy_node.log, px4_*.log,
and the swarm_config.yaml it ran with).

Paths can be overridden if your setup differs:
   PX4_DIR=~/PX4-Autopilot  WS_SETUP=~/uav_ws/install/setup.bash

-------------------------------------------------------------------------------
IF THE DRONES FLIP / TUMBLE / "CLASH" AT TAKEOFF (found 2026-10-13)
-------------------------------------------------------------------------------
Symptom: the drones never leave "WAITING FOR TAKEOFF", tip over and skid on
the ground; the PX4 logs show "Accel #0 fail: TIMEOUT!", "Attitude failure",
"High Accelerometer Bias", "Compass needs calibration", and Gazebo may abort
with "ODE INTERNAL ERROR ... aabbBound". Not the swarm code -- PX4 is not
getting its IMU data from Gazebo on time.
Two causes, both handled by launch_all.sh:
 1. Gazebo's message transport using the campus network instead of the
    machine itself. Fix: GZ_IP=127.0.0.1 for Gazebo, every PX4 and the live
    view (launch_all.sh and live_view.sh set it; in manual mode it is in
    every PX4 terminal line above -- do not leave it out).
 2. Bad sensor biases carried over from a run where the drones tumbled:
    PX4 saves its in-flight bias estimates when it disarms and loads them
    next time. launch_all.sh turns that off (SENS_IMU/MAG/BAR_AUTOCAL = 0;
    saved, so manual runs after any launch_all.sh run are covered too).
    If drones still start with "High Accelerometer Bias", reset the saved
    PX4 parameters (nothing running), then do one launch_all.sh run:
        mkdir -p ~/px4_params_old && for i in 0 1 2 3 4 5; do mkdir -p ~/px4_params_old/$i; mv ~/PX4-Autopilot/build/px4_sitl_default/rootfs/$i/parameters*.bson ~/px4_params_old/$i/ 2>/dev/null; done

-------------------------------------------------------------------------------
THE SCENARIOS -- what to expect (times = seconds after the nodes start)
-------------------------------------------------------------------------------
"test"  = a run of THIS folder's launch_all.sh on 2026-10-05: one simulation
          alone with the Gazebo GUI, i.e. exactly how you will record.
"optim" = the optimizer's trials with these exact values. Those ran 2-4
          simulations at once on the machine; a lone simulation often finishes
          the chase faster, so where they differ, trust the "test" lines.
A lone run is very repeatable but not perfectly deterministic -- if a take
does not show the behaviour, just run it again or use the alternative.

rec1_kill_go2  --  RECORDING 1 -- successful neutralization, enemy_2
   enemy_2  seed 1  spawn [-1.0, -110.5] (180 deg on the 110 m ring)
   expect: engage ~34 s, neutralized at ~43 s; no return to patrol
   test  : engage 34, KILL 43
   optim : engage 34, KILL 43
   optim : engage 34, KILL 43

rec2_returns_go2  --  RECORDING 2 -- two returns (one long, clearly visible), then the kill, enemy_2
   enemy_2  seed 1  spawn [-1.0, 109.5] (000 deg on the 110 m ring)
   expect: engage ~19 s, return ~40 s, ~37 s of patrol, re-engage ~77 s, return ~91 s, re-engage ~92 s, neutralized ~97 s (let it run ~105 s)
   test  : engage 19, return 40 (risk_trail), engage 77, return 91 (risk_trail), engage 92
   test  : engage 19, return 40 (risk_trail), engage 77, return 91 (risk_trail), engage 92, KILL 97
   optim : engage 19, KILL 33
   optim : engage 19, return 40 (risk_trail), engage 44, KILL 57

rec3_go3  --  RECORDING 3 -- mission vs enemy_3, ends in a kill
   enemy_3  seed 1  spawn [-78.78, -78.28] (225 deg on the 110 m ring)
   expect: engage ~36 s; then EITHER neutralized ~45 s, OR one return ~57 s, re-engage ~59 s, neutralized ~65 s (2 + 2 of 4 test runs)
   test  : engage 35, KILL 46   (no GUI)
   test  : engage 36, return 57 (risk_trail), engage 60, KILL 67   (no GUI)
   test  : engage 36, KILL 45
   test  : engage 36, return 57 (risk_trail), engage 59, KILL 65
   optim : engage 35, return 49 (risk_trail), engage 50, return 61 (risk_trail), engage 68, KILL 82
   optim : engage 35, return 48 (risk_trail), engage 49, return 60 (risk_trail), engage 67, KILL 81
   optim : engage 35, return 48 (risk_trail), engage 49, return 59 (risk_trail), engage 66, KILL 80

rec2b_returns_go2  --  alternative for recording 2: two quick returns, enemy_2
   enemy_2  seed 2  spawn [76.78, -78.28] (135 deg on the 110 m ring)
   expect: engage ~29 s, return ~41 s, re-engage ~42 s, return ~53 s (short turn-backs)
   test  : engage 29, return 41 (risk_trail), engage 42, return 53 (risk_trail)
   test  : engage 29, return 42 (risk_trail), engage 43, return 53 (risk_trail)
   optim : engage 29, return 41 (risk_trail), engage 42, KILL 48

rec2c_return_kill_go2  --  alternative for recording 2: one return, then the kill, enemy_2
   enemy_2  seed 2  spawn [76.78, 77.28] (045 deg on the 110 m ring)
   expect: engage ~20 s, return ~40 s, re-engage ~44 s, neutralized ~58 s
   test  : engage 20, return 40 (risk_trail), engage 44, KILL 58
   test  : engage 20, return 41 (risk_trail), engage 45, KILL 59
   optim : engage 20, return 40 (risk_trail), engage 45, KILL 58

rec1b_kill_go2  --  backup for recording 1 (enemy_2 kill) -- not tested for recording
   enemy_2  seed 1  spawn [109.0, -0.5] (090 deg on the 110 m ring)
   expect: engage ~24 s, neutralized at ~33 s
   optim : engage 24, KILL 33
   optim : engage 24, KILL 33

rec3b_go3_kill  --  backup for recording 3: quick kill vs enemy_3 -- not tested for recording
   enemy_3  seed 1  spawn [76.78, 77.28] (045 deg on the 110 m ring)
   expect: engage ~20 s, neutralized at ~33 s
   optim : engage 20, KILL 33
   optim : engage 20, KILL 33

rec4_showcase_go5  --  RECORDING 4 (video enemy go5) -- evasion, return, re-engagement, kill
   enemy_5  seed 3  spawn [-1.0, 109.5] (000 deg on the 110 m ring)
   expect: engage ~20 s, enemy notices at 40 m and evades, return ~30 s, re-engage ~34 s, enemy TIRED, neutralized ~44 s
   test  : engage 20, return 31 (risk_trail), engage 34, KILL 43
   test  : engage 20, return 30 (risk_trail), engage 34, KILL 44
   optim : (none -- go5 is the video enemy, written after the optimization)

rec4b_showcase_go5  --  alternative go5 showcase (longer final chase)
   enemy_5  seed 1  spawn [-1.0, 109.5] (000 deg on the 110 m ring)
   expect: engage ~19 s, return ~31 s, re-engage ~33 s, enemy evades again, neutralized ~54 s
   test  : engage 19, return 31 (risk_trail), engage 33, KILL 54
   optim : (none -- go5 is the video enemy, written after the optimization)

About the "returns" (recording 2): a return is triggered by ROUTE EXPOSURE
(cause=risk_trail): the chase has pulled the swarm too far from its patrol
route, so it drops back to patrol. If the enemy is still within engage range
it re-engages about a second later -- on video, the swarm brakes and turns
back towards the route, then turns onto the enemy again. If the enemy has
moved out of range, the swarm really patrols until it comes back in range
(the long returns: N=5 rec2_returns_go2, N=4 rec2b_long_return_go2).
A return caused by "futility" (the chase is not closing) appears in the N=4
backup rec3b_go3_evasion.

-------------------------------------------------------------------------------
THE VIDEO ENEMY (go5) -- code_enemy_go5.py
-------------------------------------------------------------------------------
Written 2026-10-08 ONLY for the videos, AFTER the optimization: the swarm's
values were tuned against go2 (and checked on go1/go3/go4), not against go5,
so runs against go5 are demonstrations, not results. It uses the same
speed cap (10 m/s), arena, takeoff, kill handling and slew limit as every
other enemy; only how it chooses its velocity is new:
  INTRUDE  heads for the swarm's patrol route on a smoothly wandering, random
           heading at a drifting 2.5-5 m/s (curved paths, not straight lines)
  EVADE    notices the swarm at 40 m (go1-go4: 15 m) and runs away from the
           threat-weighted direction of ALL drones (it looks for the gap in
           the formation) with random jinks of up to 45 deg every 1.5-3 s,
           sprinting at 9 m/s
  TIRED    after 12 s of sprinting it slows to 5 m/s until it recovers
  -> on video: detection and engagement long before the enemy reacts; an
     evasive, jinking target; the chase dragging the swarm off its route
     (RETURN to patrol, cause=risk_trail); the enemy coming back and the
     swarm RE-ENGAGING; and the kill once it tires. In the live view the
     enemy's label shows its state and the red ring shows its 40 m awareness.

-------------------------------------------------------------------------------
RANDOMNESS (why the enemy looks "scripted", and --unseeded)
-------------------------------------------------------------------------------
The scenarios fix the enemy's random seed (ENEMY_SEED) so a take reproduces
the behaviour listed above. The enemy's choices are still random draws --
just the SAME draws every take. For a truly random enemy, different every
run (outcome no longer predictable -- record a few takes):
   one go : ./launch_all.sh <scenario> --unseeded
   manual : start the enemy node WITHOUT  ENEMY_SEED=...
Note go1-go4 move in straight segments between random points near the
patrol route at 3 m/s and only react inside 15 m -- that is the enemy model
the optimization used (frozen spec); go5 is the more lifelike one.

-------------------------------------------------------------------------------
LIVE VIEW (RViz2) -- what to record
-------------------------------------------------------------------------------
Gazebo's own camera is hard to use for this: the drones are 0.5 m across in a
~250 m arena, so they are either off-screen or a few pixels. live_view.py
shows the SAME simulation in RViz2: every vehicle's TRUE pose (position AND
attitude) streamed from Gazebo's physics in real time -- nothing is
re-simulated or predicted; a tilt, flip or tumble in Gazebo appears here too.
It only reads; it does not affect the flight (tested 2026-10-08: no IMU
timeouts, identical event times with and without it).
  - each x500 drawn with its real mesh at 5x size; swarm blue, enemy RED
  - trails of the last 15 s, the patrol route and its waypoint posts
  - the 2.5 m kill sphere around the enemy, and the distance from the enemy
    to the nearest swarm drone
  - a banner with the swarm's mode, read live from the swarm node's own
    log: PATROL / ENGAGING ENEMY / RETURNED TO PATROL (cause) / ENEMY
    NEUTRALIZED, and the time-stamped event list under it
  - the camera follows the swarm, and frames swarm + enemy together once
    they are within 100 m of each other
Mouse: left-drag rotate, scroll zoom, middle-drag pan (the camera keeps
following). Options: ./live_view.sh --scale 8 (bigger drones), --trail 30.
Panels (if you want them back): menu Panels -> Displays / Views.
Suggestion for the guide: record the RViz window as the main video, and
show the Gazebo window side by side or for a few seconds, to show it is
the same simulation.
Gazebo tip: in the Gazebo window, right-click a drone (x500_0 .. x500_5 in
the entity tree; x500_5 is the enemy) -> "Follow" makes its camera
track that drone.

-------------------------------------------------------------------------------
HOW THE SCENARIOS WERE CHOSEN / HOW TO PICK YOUR OWN
-------------------------------------------------------------------------------
A scenario = enemy type + where the enemy spawns + the enemy's random seed.
 - spawn: a point on a 110 m ring around the swarm, at bearing 0/45/.../315 deg
   (the optimizer's ring110_bXXX scenarios); the enemy PX4 pose = that point.
 - seed : ENEMY_SEED for the enemy node; it fixes the enemy's random wander
   choices, so the same seed + spawn gives (nearly) the same flight.
 - The optimizer flew ~2,000 trials per N. find_scenarios.py lists every one
   flown with EXACTLY this folder's values and what happened in it:

cd ~/Algorithm/sitl_code/optimal_5_run
python3 find_scenarios.py --timeline
python3 find_scenarios.py --enemy 3 --timeline     (only enemy_3)

   (a saved copy of its output is in scenario_candidates.txt)
 - Pick a line with the behaviour you want; prefer ones flown twice with the
   same outcome (repeatable). Then add an entry to scenarios.yaml, e.g.

my_scenario:
  enemy: 2
  seed: 1
  enemy_spawn: [109.0, -0.5]
  bearing: 090 deg on the 110 m ring
  what: my description
  expected: what the trial showed
  flown_with_these_exact_values: []

   and use it like the others (set_scenario.py my_scenario / launch_all.sh my_scenario).
 - Or skip the yaml: any ad-hoc name goE:sS:bBBB works directly, e.g.
     ./launch_all.sh go2:s1:b090        (enemy_2, seed 1, bearing 090)
     python3 set_scenario.py go2:s1:b090
 - Then TEST it once with launch_all.sh before recording: the optimizer's
   outcome may not repeat in a lone simulation (see "test" vs "optim" above).
   Spawn points of the ring:  b000 -1.0,109.5   b045 76.78,77.28   b090 109.0,-0.5
   b135 76.78,-78.28   b180 -1.0,-110.5   b225 -78.78,-78.28   b270 -111.0,-0.5   b315 -78.78,77.28

-------------------------------------------------------------------------------
WHAT IS IN THIS FOLDER
-------------------------------------------------------------------------------
 *.py (flight code)      byte-identical copies of sitl_code/try (MANIFEST.txt has the checksums),
                         except code_enemy_go5.py and the helper scripts, which are new
 optimal_params.yaml     EVERY configurable value used (tuned + fixed), with labels
 tuned_values.yaml       the 25 tuned values exactly as the optimizer stored them
 swarm_config.yaml       GENERATED by set_scenario.py = optimal_params + enemy spawn (nodes load it)
 scenarios.yaml          the recording scenarios + the trials they come from
 set_scenario.py         selects a scenario (writes swarm_config.yaml, prints enemy lines)
 launch_all.sh           the one-go launcher (--view adds the live view)
 live_view.py / .sh      RViz2 live 3-D view of the simulation (+ live_view.rviz)
 code_enemy_go5.py       the video enemy (NOT part of the optimization; see above)
 find_scenarios.py       lists candidate scenarios from the optimizer's trials
 scenario_candidates.txt saved output of find_scenarios.py --timeline
 test_*.py               the code's own checks (source ~/uav_ws/install/setup.bash first)
The frozen mission specs (v_max 10, rho_kill 2.5, DT 0.1, enemy v_max 10,
enemy rho_det 15) are in swarm_config.py and cannot be changed from a file.
The N=4 counterpart is ../optimal_4_run.
