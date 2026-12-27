# Archive

Scripts and results kept for the record. Nothing here is part of the current workflow, and most of
it no longer runs correctly against the current model. The body, the 8-value observation, the 90°/s
speed limit, the drag and the pump have all changed since these were written. Some still run but
measure the old setup, so treat their output as history, not as a check on today's robot. What each
one found is written up in `docs/history/` (mainly `README_2026-08_to_12.md`, sections 5.x).

Checked 2026-12-27: a few stop at an AssertionError (they patch an older `swing_robot.xml`), a
couple point at files that no longer exist, and the rest run old experiments.

## investigations/
One-off experiments, each answering one question at the time:
- `investigate_air_drag_sensitivity.py`: how much air drag the old policy could tolerate.
- `investigate_coldstart*.py` (3): why some episodes pumped up and others stalled from a dead stop.
- `investigate_damping_sensitivity.py`, `investigate_mass_sensitivity.py`,
  `investigate_mass_combinations.py`, `investigate_physical_params.py`, `investigate_torque_savings.py`,
  `investigate_planned_masses.py`: how the old controller coped with different joint damping, masses,
  body parameters and servo torque.
- `investigate_leg_grid.py`, `investigate_torso_grid.py`, `investigate_slow_pumping.py`
  (speedcap90): the weight-layout grids at 90°/s.
- `investigate_imu_angle_sensing.py`: whether one IMU can stand in for an angle sensor.
- `investigate_knee_limit.py`, `investigate_leg_variation.py`: knee range limits; unequal knees.
- `investigate_percycle_gain.py`, `investigate_reward_gradient*.py` (2): whether the reward was
  really pulling toward height.
- `investigate_rope_length.py`: how far the rope length can move from 2.25 m.
- `investigate_wall_entanglement.py`: whether the wall-avoidance term was suppressing height.

## tools/
Superseded tools:
- `scan_checkpoints.py`, `scan_knee45.py`: ranked checkpoints by the policy alone, from rest. The
  policy no longer starts the swing alone (the pump does), so that score means little now.
  `promote_by_chain.py` ranks checkpoints by the full chain instead. These also don't look in the
  per-round checkpoint folders.
- `manual_pump.py`: the first hand-coded pumping rule, watched in the viewer. Superseded by the pump
  in `pi/swing_core.py`.
- `reset_log_std.py`: a one-time fix to a model's exploration noise (2026-08).
- `analyze.py`: a one-time look at a checkpoint scan; hardcodes a path from an old session.

## results/
Output of the speedcap90 weight-layout grids (`investigate_leg_grid.py`, `investigate_torso_grid.py`).
