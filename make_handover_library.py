"""
chaintrain step 3: build a library of REAL pump handover states for training starts.

Runs the robot's own controller (pi/swing_core: boot wiggle -> phase pump) in the sim from dead
rest, under randomized physics (the training ranges) and gyro error, exactly as evaluate.run_chain
does, and stops at the moment the controller hands over to the policy. Saves the full sim state at
that moment (joint positions and velocities, and the ramped lean/knee commands) to
handover_library.npz. swing_env.SwingEnv(handover_library=...) then starts that share of training
episodes from a random entry, so the policy practises exactly the situation it takes over on the
robot, instead of 25-40 deg at rest from a random pose.

Rebuild it whenever the pump settings (pi/config PUMP_*), the body (swing_robot.xml), the lean
limits or the speed limit change:   python3 make_handover_library.py [n_states]
"""
import os
import sys
import time
from multiprocessing import Pool

import numpy as np

N_DEFAULT = 400
SEED_BASE = 100_000          # distinct from every evaluation seed set
OUT = "handover_library.npz"
MAX_SECONDS = 240.0          # = pi/config PUMP_TIMEOUT_S; a run that never hands over is skipped
GYRO_BIAS_MAX_DPS, GYRO_CAL_RESID_DPS, GYRO_NOISE_DPS = 0.2, 0.02, 0.1   # as evaluate.py's varied runs


class _NoPolicy:
    def act(self, obs):
        raise RuntimeError("the library stops at the handover; the policy must never be asked")


def one(seed):
    sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "pi"))
    import mujoco
    import config as PC
    import swing_core as PS
    import swing_env as se
    se.DISTURBANCE_PROB_PER_STEP = 0.0
    env = se.SwingEnv(episode_seconds=MAX_SECONDS + 10, domain_randomization=True)
    obs, _ = env.reset(seed=seed)
    env.data.qvel[env.swing_dof] = 0.0
    mujoco.mj_forward(env.model, env.data)
    obs = env._get_obs()
    dt = env.frame_skip * env.model.opt.timestep
    est = PS.SwingEstimator()
    ctl = PS.SwingController(_NoPolicy(), est, dt, seed=seed)
    easing = PS.TargetEasing()
    g = np.random.default_rng(seed)
    bias = np.deg2rad(g.uniform(-GYRO_BIAS_MAX_DPS, GYRO_BIAS_MAX_DPS))
    est.bias = PC.GYRO_SIGN * (bias + np.deg2rad(g.uniform(-GYRO_CAL_RESID_DPS, GYRO_CAL_RESID_DPS)))
    noise = np.deg2rad(GYRO_NOISE_DPS)
    lr, kr = PC.LEAN_RANGE_DEG, PC.KNEE_RANGE_DEG
    for k in range(int(MAX_SECONDS / dt)):
        gyro = PC.GYRO_SIGN * obs[1] + bias + g.normal(0.0, noise)
        lean_m = PS.raw_to_lean_deg(PS.lean_deg_to_raw(np.degrees(obs[2])))
        knee_m = PS.raw_to_knee_deg(PS.knee_deg_to_raw(np.degrees(obs[4])))
        try:
            out = ctl.step(gyro, lean_m, knee_m, knee_m)
        except RuntimeError:          # the controller just switched to POLICY: this is the handover state
            return dict(seed=seed, t=k * dt, qpos=env.data.qpos.copy(), qvel=env.data.qvel.copy(),
                        cmd=np.array([env.lean_cmd, env.knee_cmd]), density=float(env.model.opt.density),
                        swing_deg=float(np.degrees(obs[0])))
        except PS.SwingController.SafetyStop:
            return None
        out = easing.apply(out, lean_m, knee_m, knee_m)
        out = dict(out, lean=PS.raw_to_lean_deg(PS.lean_deg_to_raw(out["lean"])),
                   knee_a=PS.raw_to_knee_deg(PS.knee_deg_to_raw(out["knee_a"])),
                   knee_b=PS.raw_to_knee_deg(PS.knee_deg_to_raw(out["knee_b"])))
        knee = 0.5 * (out["knee_a"] + out["knee_b"])
        a = np.array([2 * (out["lean"] - lr[0]) / (lr[1] - lr[0]) - 1,
                      2 * (knee - kr[0]) / (kr[1] - kr[0]) - 1], dtype=np.float32)
        obs, _, term, trunc, _ = env.step(a)
        if term or trunc:
            return None
    return None


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else N_DEFAULT
    t0 = time.time()
    with Pool(max(1, min(4, os.cpu_count() or 2))) as p:
        res = p.map(one, range(SEED_BASE + 1, SEED_BASE + n + 1))
    ok = [r for r in res if r is not None]
    if not ok:
        sys.exit("no run reached the handover -- check the pump settings")
    np.savez(OUT, qpos=np.array([r["qpos"] for r in ok]), qvel=np.array([r["qvel"] for r in ok]),
             cmd=np.array([r["cmd"] for r in ok]), seed=np.array([r["seed"] for r in ok]),
             t=np.array([r["t"] for r in ok]), density=np.array([r["density"] for r in ok]),
             swing_deg=np.array([r["swing_deg"] for r in ok]))
    t = np.array([r["t"] for r in ok]); s = np.abs([r["swing_deg"] for r in ok])
    print(f"wrote {OUT}: {len(ok)}/{n} runs reached the handover ({time.time() - t0:.0f} s). "
          f"Handover at {t.min():.0f}-{t.max():.0f} s (median {np.median(t):.0f}); swing at handover "
          f"{s.min():.1f}-{s.max():.1f} deg (median {np.median(s):.1f}).")


if __name__ == "__main__":
    main()
