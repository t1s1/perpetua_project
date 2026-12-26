# speedcap90 branch: lean/knee commanded speed <= 90 deg/s

Goal: slower, more human-speed motion. Started as an exploratory branch off main (2026-12-12).

## Changes vs main (current state, 2026-12-26 -- the dated sections below are the history)
- Joint speed: commands slew-limited to 90 deg/s (`swing_env.MAX_JOINT_SPEED_DEG_S`, `pi/config`
  same value, asserted equal in the sim tests) plus a penalty on actual joint speed over 90 deg/s.
- Observations 6 -> 8 (adds the ramped lean/knee commands). Main's old policies won't load.
- Body: as-built masses; 2x air drag in the nominal model; randomization re-centred (air 1x-3x).
- Training: action-rate penalty on the ramped command; half of rollouts start mid-swing (handover).
- Pi: hybrid controller BOOT -> PUMP (phase-keyed) -> POLICY at 30 deg; lean limits applied inside
  the controller; TARGET_TAU_S easing off; HOLD_MIN_DEG 50. `swing_core.TargetEasing` is shared by
  run_swing.py, sim_test.py and evaluate.py so the tests run the robot's real path.
- Evaluation/selection: evaluate.py logs full-chain columns; promote_by_chain.py picks best_model/
  by the full chain each round; auto_train.py gates on the varied full-chain ramp score.
- best_model/ = checkpoint 18435504; pi/policy.npz exported from it (8 inputs).

## Measured before branching (2026-12-12)
- Current policy with commands slew-limited to 90 deg/s (`pi/sim_test.py`, RATE_LEAN=RATE_KNEE=90):
  peak 37.6 deg, never reaches 55 (70.6 deg uncapped). Needs retraining.
- Physically reachable: a bang-bang pump keyed to swing phase, under the same 90 deg/s limit,
  searched over lean/knee phase offsets, hits a 130+ deg ceiling and crosses 67.5 deg in ~110 s
  (lean-only: 82 deg, ~270 s). 60 deg/s: 155 deg (~170 s). 45 deg/s: ~50 deg, too slow.
  main's hand-coded law gets only 23 deg at 90 deg/s -- its timing has no phase lead for the
  lag the cap adds, not a physics limit.

## Caveat: commanded vs actual speed
The cap is on the commanded target. The sim's lean servo (kp=40, 8.1 N*m cap) lags a fast ramp
by up to ~24 deg, then catches up: in a worst-case full-travel bang-bang test the lean joint hit
~105-120 deg/s (knee stayed under 84). The real STS speed loop is stiffer. Check the trained
policy's actual joint speeds (obs[3], obs[5]) before deciding whether this needs a stricter fix.

## Round 1-3 result, and the actual-speed penalty (2026-12-12)
Three auto_train rounds under the command cap alone: best_model peaks 74-75 deg, steady ~71,
0/15 bootstrap failures every round, but ~265-285 s to 90% (main ~190 s), reward ~half of main's.
Measured best_model's ACTUAL joint speeds (steady half of 3 deterministic episodes): lean mean
61-68, p99 213-245, max 312-365 deg/s, ~24% of the time above 90; knee mean ~60, p99 89-108,
max 151-187, 1-2% above 90. During the fast lean moments the motor sat at its 8.1 N*m cap 2/3 of
the time, the torso ran ~31 deg away from its command and hit its end stops ~10% of the time
(82.6 deg reached vs 57 max commanded): the swing flings the torso; the command cap can't stop it.

Added JOINT_SPEED_PENALTY_WEIGHT (swing_env.py, see its comment): penalizes actual lean/knee
speed above 90 deg/s, using the max over each step's physics substeps. Joint speed (human-analogue
limit) is now its own term, decoupled from torque (hardware limit). On the current best_model it
would cost ~1,640 of a ~3,630 episode return -- strong, not dominating. Training continues from
the existing lineage (reward-only change; obs/actions unchanged).

Watch: actual joint speeds (info["lean_speed_deg_s"]/["knee_speed_deg_s"]) falling while angle
holds = success. Penalty staying high, or angle dropping as speed falls = 8.1 N*m can't hold the
torso -> lighter torso / lower torso CoM (5.9aa: torso mass is the dominant lever on lean torque).

evaluate.py now logs actual joint speed per side (det_/sto_ lean_speed_p99, knee_speed_p99,
frac_over_speed_limit, speed_penalty). Header change archives the 3-round log to .bak on first run.
Baseline before penalty training (best_model, 1 episode/side): lean p99 235/215, knee p99 100/121,
26%/21% of steps over 90, penalty ~1,380/1,090 per episode (det/sto).

## Rounds 4-5 and the slow-pumping feasibility check (2026-12-12)
Rounds 1-5 under the speed penalty: best_model lean p99 176 -> 156 deg/s, penalty 723 -> 446,
but peak 72.8 -> 67.6, steady 70.3 -> 64.7, spread up to 30-34, ramp 275 -> 298 s. Speed is
being bought with height. Raw end-of-round policies: lean ~100 deg/s, swing 22-35 deg.

investigate_slow_pumping.py (no training): phase-keyed bang-bang pump, search over lean/knee
phase, lean amplitude and command rate, keeping only runs whose ACTUAL lean/knee speed p99 <= 95.
Torso variants = 0.5 kg structure capsule + lumped mass at height h above the hip (uniform 3 kg
rod = CoM 0.19 m). Best ceiling within the speed limit (360 s runs):

| torso kg | CoM 0.19 m | CoM 0.12 m | CoM 0.06 m |
|---|---|---|---|
| 3.0  | 27-30 (base) | 50 | 75 (67.5 at 281 s) |
| 2.25 | 47 | 60 | 83 (67.5 at 247 s) |
| 1.5  | 71 (306 s) | 70 (304 s) | not run |

Current weights can't pump slowly with 8.1 N*m. Lowering the torso CoM is as strong a lever as
mass: 3 kg at 6 cm above the hip beats 1.5 kg spread up the torso. Crude controller, so these are
floors on what a trained policy could do, not ceilings. Head (0.4 kg at 0.38 m) not varied.

## Torso weight grid (investigate_torso_grid.py -> torso_grid_results.jsonl, 2026-12-12)
Torso = 0.5 kg frame + lead lump (0.5/1.0/1.75/2.5 kg) at 0-36 cm above the hip in 3 cm steps,
head 0.4 kg at 38 cm; 256 pump settings per layout, actual joint speed p99 <= 95 deg/s.
Result: the boundary follows the lead's mass x height, NOT mass x height^2. Layouts reach 67.5
when lead m*h <= ~0.2 kg*m (total torso+head ~0.45 kg*m, ~4.4 N*m gravity load at full lean, about
half the 8.1 cap): 0.5 kg works even at 36 cm; 1.0 kg up to 21 cm; 1.75 kg up to 9; 2.5 kg up to 6.
Today's build is ~0.72 kg*m. Single-cell numbers are noisy (crude pump). Explorer page:
https://claude.ai/artifact/5iTLXR8mC8zmPovzQHx1wz

## Point vs spread lead at the same centre of mass (2026-12-13)
Same test, lead as a point vs spread evenly from the hip to twice that height (same mass, same CoM;
spreading raises inertia about the hip 12-22%). Best ceiling / timings reaching 67.5 (of 256):
2.5 kg CoM 6 cm: point 75 / 5, spread 75 / 5. 1.0 kg CoM 18 cm: point 72 / 1, spread 74 / 1.
1.75 kg CoM 9 cm: point 81 / 3, spread 82 / 4. No difference: only mass and CoM height matter here.

## Head 0.2 kg grid (torso_grid_results_head0.2.jsonl, 2026-12-19)
Same grid with the head at 0.2 kg. Upper limit holds across both heads: layouts fail once the
whole torso+head mass x height passes ~0.43-0.47 kg*m. The lighter head frees ~0.08 kg*m, so
1.0 kg lead works up to 30 cm (vs 21), 1.75 kg to 15 (vs 9), 2.5 kg to 9 (vs 6). New: a floor.
With the 0.2 kg head, a 0.5 kg lead below ~27 cm (and 1.0 kg at 0-3 cm) only reaches ~42 deg:
too little lean leverage to pump. Explorer page has a 0.2/0.4 kg head selector.

## Recommendation for head 0.2 kg, lead height 15-30 cm (2026-12-20)
Filled in 0.75 and 1.25 kg leads at 15-30 cm (torso_grid_results_head0.2_fill.jsonl).
Timings reaching 67.5 (of 256) / best ceiling:
- 0.5 kg: only 27-30 cm (2, 1 hits). 1.75 kg: only 15 cm (1). 2.5 kg: none.
- 0.75 kg: 1/79 at 15, then 4-5 hits and 80-86 deg at every height 18-30; fastest 260-283 s.
- 1.0 kg: 2-5 hits 15-27 (best at 18: 5 hits, 78 deg), 1 hit at 30.
- 1.25 kg: 4 hits at 15-18, 2 at 21-24, none at 27-30.
Pick: 0.75 kg lead (torso 1.25 kg total incl. 0.5 kg frame), centred ~24 cm: widest working band,
+-6 cm of slack, whole upper body ~0.35 kg*m (mid of the ~0.3-0.45 band). Runner-up 1.0 kg at 18-21 cm.

## Leg weight grid (investigate_leg_grid.py -> leg_grid_results.jsonl, 2026-12-21)
Recommended torso (0.5 kg frame + 0.75 kg lead at 24 cm, head 0.2 kg), leg weight 0.5-1.5 kg at
10-30 cm below the knee (shin rod ~0.41 kg from default density, unchanged). EVERY layout reached
67.5 at human speed (3-9 of 256 timings). Leg weight mostly sets ramp speed: 0.5 kg at 10 cm only
just reaches 67.5 (322 s); 1.0 kg at 30 cm is fastest (218 s). Real robot's 1 kg at 20 cm: 8 hits,
78 deg, 300 s. The model's 1.5 kg at the feet isn't needed.

## As-built masses in the model (2026-12-21)
swing_robot.xml now matches the real robot, all bare-frame weights measured by the user:
torso frame 0.47 kg (spread) + 0.75 kg lead at 24 cm; head frame 0.15 kg + head lead at 7.5 cm
above the torso connection (45.5 cm above the hip); shins 0.70 kg (both) + 1.0 kg lead at 25 cm.
Head lead set to 0.06 kg, not the as-built 0.18: human-speed test with this body gave
0.18 kg -> 63 deg best, reaches 67.5 only at 347 s (upper body 0.41 kg*m, at the ceiling);
0.06 kg -> 77 deg, 286 s (0.35 kg*m); none -> 69 deg, 315 s. User can adjust in 30 g steps.
Domain randomization re-centred on these (torso frame, torso lead, head frame, head lead, leg
lead each as their own term). The branch's previous best_model on this body: pumps (0 bootstrap
fails) but erratic, 33-133 deg peaks -- retrain. evaluate_log.csv moved to
evaluate_log.csv.bak-before-asbuilt-masses so auto_train's checks start fresh.

## Viewer ramp-up columns (2026-12-23)
Art context (user): the struggle before a regular swing is part of the piece, but too long loses
viewers -- ramp-up time is a design parameter. evaluate.py now logs det_/sto_ time_to_30deg_s
("clearly swinging"), time_to_60deg_s ("really swinging") and n_reached_60. Header change archives
the log once (auto_train checks restart). Fresh-start R9 best_model, 2-episode test: 30 deg at
~129 s, 60 deg at ~200 s (deterministic); 196 / 255 s (stochastic).

## Overshoot weight halved, stop check loosened (2026-12-24)
Fresh lineage rounds 10-11: auto_train stopped after every round (best_model overshoot 692/885 >
ERRATIC_OVERSHOOT_MAX 400), and best_model never improved after R9. Inside each round the policy
slid to motionless (raw end state: lean ~0 deg/s, 14-15/15 failed starts; EvalCallback rewards
110-670). Cause: under training's exploration noise this light body overshoots hard -- best_model
stochastic overshoot 4,390-5,036, stochastic reward -136..379, about what standing still earns.
Changes: OVERSHOOT_WEIGHT 1.2 -> 0.6 (swing_env.py; 1.2 was tuned for the heavy body, 5.9e).
ERRATIC_OVERSHOOT_MAX 400 -> 1500 (auto_train.py; monitoring only, lets sets run 3 rounds).
Watch: raw end-of-round policy staying active; det overshoot not drifting up round after round.

## Root cause of the in-round collapse: air drag mismatch (2026-12-24)
OVERSHOOT_WEIGHT 0.6 did NOT stop the collapse (rounds 11-13: raw end state still motionless, best
never replaced). Real cause: swing_robot.xml has no <option density>, so evaluate.py, EvalCallback
and every investigate_* layout test ran with NO air drag, while domain randomization trains with
density 1.2-2.4 (1-2x real air) on every episode. Same best_model, stochastic, 3 runs each:
no drag 900-4,065 reward / 72-88 deg; 1.2 -> -329..2,213 / 37-53 deg; 2.4 -> -536..260 / 17-38 deg.
The light as-built body has little momentum to carry through drag, so at training's drag levels
pumping pays about what standing still does. TensorBoard ep_rew_mean was -111..463 all along.
Layout tests REDONE with drag, as-built body (head lead 60 g), crude human-speed pump:
density 0.6 -> best 62 deg; 1.2 -> 52; 2.4 -> 38; none reach 67.5 (no speed limit: 76/58/38).
(The heavy-body main lineage: crude law 53 deg at 1.2, trained policy ~72 -- training can beat the
crude pump by ~20 deg, so these are floors.) Every earlier drag-free layout result in these notes
is optimistic by an unknown amount until the robot's real drag is measured.
Next: measure the real robot's free decay to calibrate density, then put that density in the
nominal XML (so eval matches training) and centre the randomization range on it.

## Air drag moved into the nominal model (2026-12-24)
Real drag can't be measured until later in the build, and the robot will be clothed in flowing
fabric (user's partner), so assume MORE than idealized-body drag. swing_robot.xml <option> now has
density 2.4 (2x real air) -- evaluation, EvalCallback, watch_policy and layout tests all see drag
now. Training randomizes 1.2-3.6 (1x-3x real air), was 1.2-2.4. _OPTION_ANCHOR updated to match.
investigate_air_drag_sensitivity.py still expects the old drag-free <option> line and will need
its anchor updated before reuse. evaluate_log.csv -> evaluate_log.csv.bak-before-nominal-drag
(scores before and after are not comparable). Resume from current best_model (it already trained
under drag). User has plenty of spare lead if more mass is needed against drag.

## Real cause of the collapse: pinned controls dodging a noise tax (2026-12-25)
With drag in evaluation too, rounds still slid to motionless. Checked the policies directly: the
raw end-of-round policy's mean action sat past the [-1,1] limits 100% of steps (lean -1.45, knee
+1.45): clipped, constant, motionless. Best model: lean pinned past -1 on 96% of steps.
Why: ACTION_RATE_WEIGHT charged change in the RAW action, so exploration noise alone (std 0.15)
cost ~0.09/step, ~1,600/episode. Pumping in drag earns ~900, so pinning (noise clipped away,
zero change, zero penalty) won. Fix: action_rate_penalty now uses the change in the slew-limited
COMMAND, normalized to [-1,1] (swing_env.py step()). Measured per episode: noise 39 (was ~1,600),
pinned 0, full-range flips every 0.5 s 45 -- the 90 deg/s limiter already turns flips into
ramps, and the joint speed penalty covers actual speed. Archived the old lineage
(archive_20261225T145629); fresh start under consistent rules.

## Policy now sees its own ramped commands (2026-12-25)
Observation grows 6 -> 8: + the slew-limited commanded lean and knee targets (radians), exact, no
noise (swing_env._get_obs, observation_space bounds = actuator ctrlranges). Reason: with the 90 deg/s
limiter and motor lag the joint can trail its command by 20+ deg, and the policy could not tell
"command still ramping" from "motor struggling". Needs the fresh start (done anyway).
Pi side: pi/swing_core.SwingController now ramps the lean/knee commands itself at
config.MAX_JOINT_SPEED_DEG_S (90, must equal swing_env's), starting from the measured pose, and
feeds them to the policy as obs[6:8]; servo SERVO_SPEED stays as a backstop. export_policy.py
handles 6 or 8 inputs. Checked: controller passes 8 values, commands move 1.8 deg/step.
[Superseded 2026-12-26: pi/policy.npz is now exported from the branch's best_model.]

## Weight check redone in drag (2026-12-25)
Crude pump, 2x air (nominal), 90 deg/s strokes, as-built body, one weight changed at a time.
Best settled swing: as built 52 | torso lead 0.5 kg 49, 1.0 kg 54 | head lead 0 g 50, 120 g 54 |
leg lead 0.75 kg 47, 1.5 kg 49 (knee p99 123) | leg lead at 30 cm 50, at 20 cm 51.
All within ~5 deg of as-built: a flat region, no change worth a fresh restart. Mild hint that in
drag a little more upper-body leverage helps (opposite of the drag-free result); revisit if the
soft speed limit is loosened, since lean speed rises with it (102 -> 109 deg/s).

## Shorter training episodes to reward quick ramp-up (2026-12-25)
Ramp-up is the priority (exhibit viewers won't wait minutes). Fresh lineage after 9 rounds: best
model settled 39 deg, clearly swinging (30 deg) at ~177 s; the crude phase pump reaches 30 deg in
~75 s at 2x air, so there is room. Kept the "learned, not programmed" story (no hybrid controller
yet): train.py TRAIN_EPISODE_SECONDS = 240 for rollout envs only (was swing_env's 360 default);
evaluate.py and EvalCallback stay 360 s. Reward-only effect, no obs/action change: resume as is.
Reserve: hybrid controller (phase-timed pump in the Pi boot mode up to ~30-35 deg, then hand over;
train with some mid-swing starts) -- would need the wall text's "nothing was programmed" changed.

## Best-model check hardened; R10 checkpoint rescued (2026-12-25)
R10-R11 (first 240 s-episode rounds) gave the lineage's best: settled 45 deg, 30 deg at ~150 s. R12's
EvalCallback swapped best_model for a worse one (5-run noise, as in R6). train.py:
N_EVAL_EPISODES_FOR_BEST 5 -> 10, eval_freq 20k -> 40k steps. Checkpoint scan (4 deterministic
360 s runs each, 2x air): peak at 8.93-9.13M (settled 42-43, 30 deg at 149-157 s), then a real slide
through R11 (10.35M: 34 deg, 267 s) -- not just selection noise. Promoted swing_ppo_9134848_steps
(+ its vecnormalize) into swing_policy and best_model; previous files in pre_rescue_backup_20261225/.
Watch whether the slide recurs from here: if so, suspect the 240 s episodes.

## Training episodes 240 -> 180 s (2026-12-25)
R13-R18 from the rescued checkpoint, no slide: best model settled 42 -> 54 deg, peak 59, spread down
to 4 deg, 0 failed starts; 30 deg at 146 s (best yet), steady swing at 192 s. Lean p99 creeping
105 -> 109 deg/s (tighten the speed penalty if it passes ~115-120). Ramp-up improving slowly, so
TRAIN_EPISODE_SECONDS 240 -> 180 to push quick starts harder. Evaluation stays 360 s (log comparable).

## 180 s episodes reverted; swing-energy shaping added (2026-12-26)
R19-R21 at 180 s: height held (47-55 deg) but 30 deg came at 177-185 s (vs 146 s at R18) and spreads
widened to 43-52 deg. TRAIN_EPISODE_SECONDS back to 240. Diagnosis for slow ramp-up: GAMMA 0.997
weighs only ~7 s ahead, and at small swings a pump adds almost no height reward, so early pumps
earn little within that window. Added potential-based shaping (swing_env.py): reward +=
ENERGY_SHAPING_WEIGHT (100) * (SHAPING_GAMMA (0.997, = train.py GAMMA) * phi' - phi), phi =
L(1-cos th) + (L om)^2/2g in metres, ground truth; info["energy_shaping"]. Re-zeroed after the
reset seed kick. Reward-only: resume from the current best. Watch: time to 30 deg falling; settled
height not dropping (the (1-gamma)phi drain costs ~0.24/step at 50 deg).

## Energy shaping reverted; R21 checkpoint rescued (2026-12-26)
ENERGY_SHAPING_WEIGHT 100 made R22-R24 worse on every measure: best model settled 55 -> 29 deg,
spreads ~50 deg, up to 7/15 failed starts, 30 deg at ~200-210 s. Set to 0 (code kept). Scan of
R17-R21 checkpoints (4 det. runs, 2x air): all settle 50-56 deg, 30 deg at 150-165 s. Promoted
swing_ppo_15288080_steps (R21: 56 deg, 159 s) into swing_policy and best_model; previous files in
pre_rescue_backup_20261226/. Note: ramp-up varies mostly with the start -- the same seed reaches
30 deg at ~121 s in every checkpoint, the slowest seed at ~210 s.

## Starting posture test (2026-12-26)
R21 model (15288080), 2x air, deterministic, starting from REST with the chosen lean/knee pose and
either no push or a tiny +-0.03 rad/s one. Time to 30 deg swings wildly with tiny pushes for every
pose (e.g. lean -5/knee -45: 325, 98, 336 s; lean 40/knee 0: never, never, 123 s). Least erratic:
upright, knees tucked (lean 0, knee -45): 8 tiny pushes gave 102-204 s, mean ~145 s -- no better on
average than now. Conclusion: no starting pose makes the policy's start reliably fast; the opening
is a lottery on tiny initial conditions. Not modelled: the Pi's boot mode (real robot's start).
Next: hybrid controller (deterministic phase pump for the opening), user OK with the art trade-off.

## Hybrid controller built (2026-12-26)
Opening pump tuned in the sim (boot wiggle to 3 deg from dead rest, then lean/knee bang-bang on
sign(sin(phase + offset)), phase = atan2(-rate/w, angle), w = 2pi/2.9 s; 1,536 settings searched):
best lean 258.75 deg, knee 247.5 deg, full stroke -> 30 deg in ~77 s at 2x air; robust: 68-90 s over
1x-3x air, torso lead +-15%, leg lead +20%, head lead x1.5. A broad sweet spot (lean 225-292,
knee 225-270 all within ~15 s).
Pi: config.py PUMP_* (PUMP_ENABLE, PUMP_START_DEG 3, PUMP_HANDOVER_DEG 30, phases, amps,
PUMP_PERIOD_S 2.9, PUMP_TIMEOUT_S 240); swing_core.SwingController modes BOOT -> PUMP -> POLICY.
Training: swing_env handover_start_prob / handover_start_deg (start at a random 25-40 deg extreme,
random pose); train.py HANDOVER_START_PROB 0.5 for rollouts only. Evaluation unchanged.
Full-chain check, pi/sim_test.py (real Pi controller, dead rest, 2x air, R21 policy exported, not yet
handover-trained): hybrid 30 deg at 77 s, 55 deg at 161 s, peak 59 -- vs policy alone 159 s / 255 s.
sim_test now prints time to 30 deg. render_hybrid.py renders the chain to video (hybrid_run.mp4:
pump from 10.7 s, policy from 89.6 s, 30 deg at 92 s, peak 59). [Superseded 2026-12-26: pi/policy.npz
is now exported from the branch's best_model.]

## Pump vs rope length (2026-12-26)
Pump settings unchanged, 2x air, dead rest: 30 deg at 42 s (1.75 m rope), 56 s (2.0 m), 77 s (2.25 m),
104 s (2.5 m). Matching PUMP_PERIOD_S to the real period (2.66/2.84/3.01/3.16 s) changes it by <=3 s,
so PUMP_PERIOD_S stays 2.9 (user's call; real period at 2.25 m is 3.01 s). Shorter rods are a real
ramp-up lever (smaller arc in metres for the same angle; the policy would need retraining).
2.75 m not valid in the sim: the legs reach the floor.

## Full-chain columns in evaluate.py (2026-12-26)
evaluate.py now also runs the real Pi controller (pi/swing_core: boot -> pump -> policy) from dead rest,
4 runs x 300 s, nominal model: chain_handover_s, chain_time_to_30deg_s, chain_time_to_55deg_s,
chain_n_reached_55, chain_peak_last60_deg, chain_faults. Adds ~20-40 s per evaluation.
Old rows migrated with blank chain columns (backup: evaluate_log.csv.bak-before-chain-columns).
First handover-trained best: handover 75 s, 30 deg 76 s, 55 deg 146 s (4/4), last-60 s peak 61 deg.

## Gating on the full chain (2026-12-26)
evaluate.py adds 8 VARIED chain runs (domain randomization incl. 1x-3x air + sensor noise, fixed seeds
1001-1008): chainv_ramp_s = mean time to 55 deg, never = 300 s (lower is better), chainv_n_reached_55,
chainv_peak_last60_deg, chainv_faults. auto_train.py main_chain() gates on it (CHAIN_GATING = True;
False = old policy-alone gating): stop on any fault, a >=60 s one-round jump, a 4-round slide of
>=20 s, a 5-round stall within 5 s, or 3 rounds in a row at <=180 s. Policy-alone numbers printed only.
Baseline (current best, R3): ramp 204 s, 5/8 reach 55 deg (the 3 misses are the ~3x-air runs), 0 faults.
Backups: auto_train.py.bak-before-chain-gating, evaluate_log.csv.bak-before-chainv-columns.

## Checkpoint scan by full chain (2026-12-26)
88 handover-era checkpoints (every 2nd, 15.39M-23.50M steps), 8 varied chain runs each (seeds 1001-1008).
Most 200-230 s; a cluster at 17.7M-18.5M scored 173-187 s. Re-checked the top 4 + current best on
NEW seeds (2001-2008) to remove the luck of picking the max: 18435504 = 207 s (5/8), 55 deg at 130 s in
2x air; 17919696 (scan winner, 173) = 222 s; current best_model = 244 s (3/8), 137 s in 2x air.
Lessons: 8 varied runs carry roughly +/-20 s of noise; the scan max was partly luck; 18435504 is a
modest real improvement. checkpoint_scan_upload.tar (13 MB, gitignored) can be deleted.

## Adopted 18435504 (2026-12-26)
best_model/ = checkpoint 18435504 (previous best in best_model_backup_before_18435504/). pi/policy.npz
re-exported from it (8 inputs; main's old 6-input file kept as pi/policy_main_6input_backup.npz).
pi/sim_test.py, dead rest, 2x air: 30 deg at 77 s, 55 deg at 127 s, peak 65.6 deg.
Note: train.py re-scores best_model on startup by the policy-alone reward, so the next training run
can replace it with any checkpoint that beats that score, whatever its full-chain score.

## Pre-merge review fixes (2026-12-26)
An independent review found: latest work uncommitted; run_swing.py eased (TARGET_TAU_S 0.1) and clipped
lean at 70 AFTER the controller, untested -- with both, the swing never reached 55 deg in the sim.
Fixed: easing off; lean limits inside SwingController (so obs[6] = what the servo gets); shared
swing_core.TargetEasing used by run_swing.py, sim_test.py and evaluate.py. Pump re-checked under the
70 deg limit (25-setting grid): current phases still best. sim_test: 30 deg 77 s, 55 deg 130 s, peak 64.
Chain test fixed: gyro bias calibrated out (varied runs: bias +/-0.2, cal error +/-0.02, noise 0.1
deg/s), no random kicks, new gating seeds 3001-3008. 18435504 re-baselined: 4 nominal 55 deg at 130 s,
peak 65; 8 varied ramp 155 s (7/8), no faults. CHAIN_TARGET_RAMP_S 180 -> 140; gating ignores rows
before CHAIN_GATING_START_TIMESTAMP. HOLD_MIN_DEG 55 -> 50 (55 never held at ~3.3x air).
best_model/ now chosen by promote_by_chain.py (16 varied runs, seeds 5001-5016) between train.py and
evaluate.py; train.py's EvalCallback writes best_model_candidate/ (SELECT_BEST_BY_CHAIN). Tested both
keep and promote paths. Text fixes; 5 investigate_* scripts marked HISTORICAL (fail on current xml).

## Lean ceiling 70 -> 75 (2026-12-26)
User: torso is lighter now, so less force on the cord stop (taut ~85 deg). LEAN_CMD_MAX_DEG = 75.
sim_test: 30 deg 77 s, 55 deg 127 s, peak 65. Chain: nominal 55 deg at 127 s; varied ramp 151 s (7/8),
no faults. Pump phases re-checked at 75: current settings still best (within 1-3 s of neighbours).

## Second review fixes (2026-12-26)
- pi/run_swing.py crashed on its first tick (logf not passed to active_run; also on main) -> fixed;
  mock run of the real loop against the sim reached 'done' (hold complete) at ~145 s.
- Gyro bias stored in the controller's sign (GYRO_SIGN * mean raw) in run_swing and the chain test.
- train.py clears best_model_candidate/ each round and no longer seeds it, so the candidate is that
  round's best (before: never rewritten after round 1).
- pick_resume_source: when both rows have chain scores, resume from best_model if swing_policy's
  varied ramp is >20 s worse, reaches 55 deg in fewer runs, or faults (the bootstrap rule could never
  fire). On the last set's log it now picks best_model (253 vs 156 s). auto_train prints the
  round-end policy's chain score with a warning.
- promote_by_chain re-scores best_model every time (no cache) and re-exports pi/policy.npz after a
  promotion. auto_train refuses to start if CHAIN_GATING and SELECT_BEST_BY_CHAIN disagree.
- Chain test: joints/commands rounded to servo counts; drift/gyro draws follow the run seed.
  18435504 (cloud): nominal 55 deg at 127 s, varied ramp 152 s (7/8). Mac scores run ~5 s higher.
- Robot: head lead now 60 g (user, 2026-12-26), matching the sim.

## Parked (not built)
- Push detection: if the swing gains height faster than the robot's own pumping could explain
  (e.g. a visitor pushes it), stop or go limp. The policy has no memory, so a push would put it
  straight into "swinging"; the Pi's boot mode only runs below 10 deg. User: keep in back pocket.

## Run
From this folder: `python auto_train.py`. If the warm start won't adapt,
`archive_old_model.py` + a fresh start is the fallback.
