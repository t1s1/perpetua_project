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
