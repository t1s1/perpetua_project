# chaintrain branch: train for the full chain (boot -> pump -> policy)

Started 2026-12-26 from main (speedcap90 merged). Running log of what was tried and why.
`BRANCH_NOTES.md` (speedcap90) has the history up to here.

Plan, one change per set of rounds so each one's effect is visible:
1. Pick best_model/ from ALL of a round's checkpoints by the full chain (not one policy-alone pick).
2. Train with the robot's 75 deg lean ceiling, clipped exactly as pi/swing_core does.
3. Start training episodes from real pump handover states (a library made by running boot + pump
   in the sim under varied physics), instead of 25-40 deg at rest from a random pose.
4. Last, on its own and easy to remove: reward climbing quickly after the handover.
Success = lower varied chain ramp score and faster time to 55 deg at 2x air (start: 18435504 lineage,
~130 s nominal, ramp ~152-157 s), without losing height or reliability.

## Step 1 + housekeeping (2026-12-26)
- train.py: checkpoints go to checkpoints/round_<UTC time>/ (path in checkpoints/LATEST_ROUND.txt),
  so a round that resumes from best_model (lower step count) can't overwrite older checkpoints.
  Older tools that glob checkpoints/*.zip (scan_checkpoints.py, scan_knee45.py, promote_checkpoint.py)
  don't look in the round folders.
- promote_by_chain.py: screens every checkpoint of the round + best_model_candidate/ on 4 varied
  chain runs (seeds 6001-6004), confirms the top 3 and best_model/ on 16 (5001-5016), promotes only
  if >= 5 s better (PROMOTE_MARGIN_S) with no faults; backs up and re-exports pi/policy.npz. Runs on
  up to 4 cores. Tested in the cloud: keep and promote paths, ~3 min for 5 checkpoints on 2 cores.
- auto_train.py CHAIN_GATING_START_TIMESTAMP reset to 2026-12-26T23:12:43 UTC: the stall check would otherwise
  count speedcap90's last 5 flat rounds and stop this branch after one round.

## Step 1 result (2026-12-27, 3 rounds)
Works, finds nothing: 63 checkpoints screened, top 3 each round confirmed at 164-165 s vs best_model
163 s on 16 runs -- never 5 s better, so best_model/ (the speedcap90 merge's best) kept. Screening
scores bunched at 176-177 s: the lineage is flat, every checkpoint about as good as every other.
evaluate (gating seeds): best_model 156 s, 7/8, 55 deg at 130 s nominal, no faults. Round-end policy
157-164 s. In the varied runs the ~3x-air ones never reach 55 and count 300 s each, which sets a floor.
Conclusion: selection can't help a flat lineage; the training itself has to change (steps 2-4).

## Step 2 (2026-12-27): train with the robot's lean limits
swing_env clips the lean target to LEAN_TARGET_MIN_DEG..LEAN_TARGET_MAX_DEG (-5..75) before the slew
limit, as SwingController does; handover-start poses clipped the same way. Action mapping unchanged
(-5..80), so the current policy carries over. sim_test.py and evaluate.run_chain assert the limits
equal pi/config's. check_env passes; full-throttle lean command tops out at 75.0.

## Step 2 result (2026-12-27, 2 rounds)
Stopped by the stall check: best_model's ramp score was 155.9 s for 5 rows (3 from step 1, 2 from step 2),
because nothing was promoted. Rows: [('00:37', 'best_model/b', '155.9'), ('00:38', 'swing_policy', '172.8'), ('00:55', 'best_model/b', '155.9'), ('00:57', 'swing_policy', '162.6')]. Round-end policies 173 s and 163 s, no better than
best_model; no checkpoint beat it by 5 s. No visible gain from the 75 deg clip, as expected (the robot's
controller already clipped there). Kept: it removes a train/deploy mismatch at no cost.

## Step 3 (2026-12-27): training starts from real pump handovers
make_handover_library.py runs boot + pump (pi/swing_core) from dead rest under randomized physics and
gyro error (as evaluate's varied runs), stopping at the handover; saves joint state + ramped commands to
handover_library.npz (400/400 reached it; handover at 56-107 s, median 80; swing 28-31 deg). SwingEnv
(handover_library=...) starts the handover share of episodes (train.py HANDOVER_START_PROB 0.5) from a
random entry; physics stay the episode's own random draw. train.py uses it whenever the file exists.
Check: best_model from 6 library starts (nominal physics) reaches 55 deg 49-52 s later (chain: 130-77=53).
Rebuild the library if the pump settings, body, lean or speed limits change.
CHAIN_GATING_START_TIMESTAMP reset to 2026-12-27T01:02:12 UTC for this step.

## Step 3 result, set 1 (2026-12-27)
Promotion in round 2. New best vs previous: gating ramp 152.9 vs 155.9 s, promotion runs 157 vs 163 s
(14/16 vs 13/16), 55 deg at 2x air 127 vs 130 s, last-minute peak 66.3 vs 63.7 deg, no faults.
The round-end policies lost the ability to start alone (policy-alone 9/15 then 15/15 failed starts):
fine with the pump, but the controller never went back to the pump once the policy had control.

## Controller fallback to the pump (2026-12-27, pi/ only)
swing_core: under the policy, if the swing amplitude (half the peak-to-peak range over HOLD_WINDOW_S)
falls below PUMP_FALLBACK_DEG (15) after >= FALLBACK_MIN_POLICY_S (10 s) of policy control -> PUMP,
or BOOT if under PUMP_START_DEG; under the pump, amplitude < PUMP_TO_BOOT_DEG (2) for 10 s -> BOOT.
Hand-back as before (recent |peak| >= 30). Pump/boot timeouts count from the last fallback.
Amplitude (not max |angle|) because after a near-stop the integrated gyro angle can sit a few deg
off zero, which a max-|angle| reading took for swinging -- the first version got stuck in the pump.
The pump phase is now taken about the swing's centre for the same reason. The first BOOT -> PUMP
switch keeps the original |peak| rule (amplitude-based made the start 6 s slower).
Tests (best_model of step 3): 10 s "grab" at 200 s (swing velocity bled off): without the fallback it
never recovers (stays ~3 deg); with it, back to 55 deg 117-162 s after release, 4/4. From dead rest
unchanged or slightly better: nominal 55 deg 124 s (was 125), varied ramp 149.5 s (was 152.4), no faults.
run_swing.py mock run against the sim: completes (hold done at ~140 s).

## Step 3 result, set 2 (2026-12-27)
No promotion (best_model = step 3 set 1's). Its scores moved only because the controller changed (pump
centring): gating ramp 149.6 s, 55 deg at 124 s nominal, peak 66 deg, no faults. Round-end policies
150.8-151.6 s -- flat again. Step 3 is done: ~3-6 s gained over speedcap90's best.

## Step 4 (2026-12-27): cost for time spent below 55 deg
swing_env: RAMP_PENALTY_WEIGHT = 0.25 per step while the recent peak (max |angle| over 5 s) is under
RAMP_TARGET_DEG = 55. From a library handover, the current best pays ~580 of ~6,270 episode reward
(46 s below 55), so each second saved is worth ~12.5. From-rest episodes (no pump in training, and the
policy can't start alone any more) pay a flat ~3,000 -- no gradient, only an offset. Set the weight
to 0 to undo. CHAIN_GATING_START_TIMESTAMP reset to 2026-12-27T03:27:22 UTC.

## Step 4 result (2026-12-27): off
One set at 0.25: no promotion; round-end policies 162 / 154 / 155 s varied ramp (step 3's last: 152),
55 deg at 2x air 130-132 s (was 127). best_model unchanged (149.6 s, 124 s, peak 66, no faults).
Leaning worse, nothing better among 60 checkpoints -> RAMP_PENALTY_WEIGHT = 0 (code kept).
Branch summary: steps 1-3 + the controller's pump fallback and centred pump phase. vs speedcap90's
best: 55 deg at 124 vs 130 s (2x air), peak 66 vs 64 deg, varied ramp ~150 vs ~156 s.

## Review 3 fixes (2026-12-27)
- swing_core: after the first start, every mode switch uses the drift-proof amplitude, hand-back
  (PUMP -> POLICY) included -- the max-|angle| hand-back made POLICY <-> PUMP flap every 10 s with a
  drifted estimate (14-53 mode changes). "Ever left BOOT" flag instead of fallbacks == 0. Pump timeout
  counts from the last time the pump took over; boot timeout from the last PUMP -> BOOT; messages show
  the amplitude and, after a fallback, ask whether the swing is being held. No fallback when the pump
  or the boot wiggle is disabled (PUMP_ENABLE=False flapped POLICY <-> BOOT).
  Disturbance tests (8 runs each, nominal + varied): from rest unchanged (55 deg 118-121 s nominal);
  20 deg drift + knock-down: 2/8 recover, max 7 mode changes (was 0/8, up to 53); two 60 s holds: 7/8
  recover, no faults (was 2/8, 8 faults); knock-downs/grabs/grab during pump: 7/8 (the 8th never
  reaches 55 even from rest). A 200 s hold still ends in a boot-timeout SafetyStop (150 s), which
  run_swing handles by settling and starting a new cycle. run_swing mock with a 20 s grab: BOOT ->
  PUMP -> POLICY and the cycle completes.
- swing_env: one draw for the handover share (two draws gave ~50% library + 25% synthetic + 25% rest).
- handover_library.npz rebuilt with the current controller (centred pump phase) and commands rounded to
  servo counts: 400/400, handover 56-112 s (median 79), swing 29.2-31.1 deg.
- promote_by_chain: exits 1 if the policy export fails (auto_train stops); duplicate candidates dropped.
- run_swing CSV log gains mode and fallbacks columns. .gitignore: auto_train_run*.log.
