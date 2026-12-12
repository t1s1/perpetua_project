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

## Run
From this folder: `python auto_train.py`. If the warm start won't adapt,
`archive_old_model.py` + a fresh start is the fallback.
