# Perpetua: how-to

Perpetua is a robot that swings a playground swing on its own. A small figure sits on the seat and
pumps the way a person does: it leans its torso back and forth and folds and extends its legs, at
about human speed (90°/s at most). It starts from dead still, struggles for a minute or so, then
swings properly, holds it, comes to rest, and starts again.

This file is the manual: what the parts are, how to run them, and which settings matter. The
history (why things are the way they are) is in `docs/history/`. Code comments that cite "README
5.x" or "BRANCH_NOTES" point there.

---

## 1. How it works

**On the robot** (`pi/`), every cycle:
1. **BOOT**: a small wiggle that rocks the dead-still swing until it moves a few degrees.
2. **PUMP**: a hand-timed pump. It reads the swing's phase from the gyro and leans and tucks at
   fixed points in each swing. This takes the swing from ~3° to 30° in about 75 s.
3. **POLICY**: the trained neural network takes over at 30° and builds to ~60–66°.
4. **HOLD**: once the swing has stayed at 50° or more for 30 s, the run ends. The robot holds still
   while the swing dies down, re-zeroes its gyro, and starts again.
- **Fallback:** if the swing dies down under the policy (a visitor grabs the seat), the controller
  drops back to the pump, or to the wiggle if the swing has stopped, and works its way up again.

**In the simulation** (MuJoCo): `swing_robot.xml` is the body (as-built masses, 2.25 m rods, air
drag at 2× real air for the fabric). `swing_env.py` wraps it for training. The network is trained
with PPO (Stable-Baselines3). Half of the training episodes start from real pump handovers
(`handover_library.npz`) and half from rest.

**Judging models:** each model is scored by the *full chain*. That means the robot's own controller
code (`pi/swing_core.py`) drives the simulation from dead rest, wiggle, pump and policy, exactly as on
the robot. The headline number is the **ramp score**: the mean time to reach 55° over 8 runs with
varied physics (air 1–3×, masses, gyro errors), counting a run that never gets there as 300 s.
Lower is better.

---

## 2. Everyday commands

Run these from this folder on the Mac. On macOS the viewer scripts need `mjpython` instead of
`python3`.

| What | Command |
|---|---|
| Train a set of rounds (train, pick the best checkpoint, evaluate; stops itself) | `python3 auto_train.py 2>&1 \| tee auto_train_run.log` |
| See the key lines of that log | `grep -E "Resuming from\|promote_by_chain\|-> \|--- round\|swing_policy round-end\|Stopping\|safety stop" auto_train_run.log` |
| Evaluate the current best model by hand (appends to `evaluate_log.csv`) | `python3 evaluate.py` |
| Watch the robot chain in the viewer | `mjpython watch_policy.py` (add `--policy` for the network alone) |
| Render a video of the chain | `python3 render_hybrid.py 240 run.mp4` |
| Test the Pi code against the sim (no hardware) | `python3 pi/sim_test.py 300` |
| Export the best model for the robot | `python3 pi/export_policy.py` (writes `pi/policy.npz`; promotion does this for you) |
| Look at the body, no control | `mjpython view_model.py` |

Then copy `pi/` to the Raspberry Pi (`policy.npz` included).

### What a training set does
`auto_train.py` runs up to 3 rounds. Each round:
1. `train.py` trains 1M steps, resuming from `swing_policy.zip`. If that model's full-chain score
   has slipped more than 20 s behind the best model's, it resumes from `best_model/` instead.
   Checkpoints go to `checkpoints/round_<time>/`.
2. `promote_by_chain.py` screens every checkpoint of the round on 4 varied full-chain runs, then
   checks the top 3 and the current best on 16 runs. A checkpoint is promoted only if it's at
   least 5 s better with no faults; the old best goes to `best_model_backup_<time>/`, and
   `pi/policy.npz` is re-exported.
3. `evaluate.py` logs the best model and the round-end model to `evaluate_log.csv`.

It stops early on a fault, a sudden 60 s jump, a steady slide, five flat rounds (a stall), or three
rounds at or under the 140 s target.

### Rebuild the handover library
Whenever you change the pump settings (`PUMP_*` in `pi/config.py`), the body, or the lean or speed
limits:
`python3 make_handover_library.py` (~2–5 minutes; writes `handover_library.npz`).

### Start over with a fresh model
Only after a change that makes the old model meaningless (a new joint, a different observation):
`python3 archive_old_model.py` moves all training state into `archive_<time>/` after asking.
Nothing is deleted. To put a particular checkpoint in place by hand:
`python3 promote_checkpoint.py checkpoints/round_.../swing_ppo_<steps>_steps.zip`.

---

## 3. On the robot

`pi/SETUP.md` has the full bring-up order (IMU check, servo scan, torque limits, step test, dry run,
first powered run). In short, on the Pi:

| What | Command |
|---|---|
| Run the installation (repeating cycles) | `~/pi/run.sh` (`--cycles 1` for one cycle, `--dry-run` with torque off) |
| Hold the zero pose (bench work) | `python3 hold_zero.py` |
| Live joint angles from the servos | `python3 joint_angles.py` |
| Servo speed check | `python3 servo_step_test.py knee 0 60` |
| Bench demo of the pumping motion | `python3 demo.py` |
| **Measure drag (ringdown)** | `python3 ringdown.py clothed` (or `bare`), then on the Mac `python3 ringdown_fit.py pi/logs/ringdown_*.csv` |

`run_swing.py` logs each run to `pi/logs/` (CSV, including the mode and the number of fallbacks).
Ctrl+C relaxes all servos, so the torso and legs drop.

---

## 4. Settings that matter

**`pi/config.py`** (robot):
- `MAX_JOINT_SPEED_DEG_S = 90`: the speed limit (must match `swing_env.py`; the tests check).
- `LEAN_CMD_MIN_DEG / LEAN_CMD_MAX_DEG = -5 / 75`: lean limits. The ceiling keeps the torso clear of
  the cord stop (taut at about 85°). Must match `swing_env.LEAN_TARGET_*`.
- `PUMP_*`: pump timing (tuned in the sim), start (3°), handover (30°), timeout (240 s).
- `PUMP_FALLBACK_DEG = 15`, `PUMP_TO_BOOT_DEG = 2`, `FALLBACK_MIN_POLICY_S = 10`: when to go back.
- `HOLD_MIN_DEG = 50`, `HOLD_SECONDS`: what counts as a finished run.
- `GYRO_SIGN`, servo IDs, torque limits: hardware facts from bring-up.

**`swing_env.py` / `swing_robot.xml`** (simulation):
- Masses (as built): torso frame 0.47 kg + 0.75 kg lead at 24 cm; head 0.15 kg + 0.06 kg lead;
  shins 0.70 kg + 1.0 kg lead at 25 cm below the knee; rods 2.25 m.
- Air drag: `<option density="2.4">` = 2× real air, a guess for the fabric. **Replace it with the
  ringdown measurement** (and re-centre `DOMAIN_RANDOMIZATION_RANGES["air_density"]`, now 1.2–3.6).
- Switched-off experiments, left as settings: `ENERGY_SHAPING_WEIGHT = 0`,
  `RAMP_PENALTY_WEIGHT = 0`.

**`train.py` / `auto_train.py`**: `HANDOVER_START_PROB = 0.5`, `TIMESTEPS_THIS_RUN`, `MAX_ROUNDS`,
`CHAIN_TARGET_RAMP_S = 140`. Reset `CHAIN_GATING_START_TIMESTAMP` when you change something, so the
stall check judges the new rounds on their own.

---

## 5. Where things are

| Path | What |
|---|---|
| `swing_robot.xml`, `swing_env.py` | the simulated body and training environment |
| `train.py`, `auto_train.py`, `evaluate.py`, `promote_by_chain.py` | training, gating, evaluation, selection |
| `make_handover_library.py`, `handover_library.npz` | real pump handovers for training starts |
| `best_model/` | the chosen model (+ `chain_score.json`) |
| `swing_policy.zip`, `vec_normalize.pkl` | where training resumes |
| `pi/` | everything that runs on the Raspberry Pi (`swing_core.py` is the controller) |
| `ringdown_fit.py` | analysis for `pi/ringdown.py` |
| `docs/` | servo requirements, cord stop geometry, and `docs/history/` (the development notes) |
| `archive/` | old investigations and tools, kept for the record (see `archive/README.md`) |
| `Perpetua size and weight (updated).xlsx` | the build's measured sizes and weights |

Not in git (stay in this folder only): `checkpoints/`, `evaluate_log.csv`, `tb_logs/`, `eval_logs/`,
the `best_model_backup_*` folders, logs and videos.

---

## 6. Current numbers (2026-12-27, simulation, 2× air)

From dead rest: clearly swinging (30°) at ~75 s, really swinging (55°) at ~120 s, peak ~65°; varied
ramp score ~146 s (7/8 runs reach 55°; the miss is near 3× air). Not yet measured on the robot.
