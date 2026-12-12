# speedcap90 branch: lean/knee commanded speed <= 90 deg/s

Goal: slower, more human-speed motion. Exploratory; `main` is untouched.

## Changes vs main
- `swing_env.py`: `MAX_JOINT_SPEED_DEG_S = 90` slew-limits the commanded lean/knee
  targets (every SwingEnv in this branch: training, eval, watch). 0 restores main's behavior.
- `pi/config.py`: `SERVO_SPEED = 1024` raw steps/s (= 90 deg/s), the same cap on the real servos.
- `swing_policy.zip` / `vec_normalize.pkl` / `best_model/` seeded from main's best_model
  (warm start; obs/action shapes unchanged, so train.py just resumes).
- No `evaluate_log.csv` / `checkpoints/` (gitignored): auto_train.py's checks start fresh here.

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

## Run
From this folder: `python auto_train.py`. If the warm start won't adapt,
`archive_old_model.py` + a fresh start is the fallback.
