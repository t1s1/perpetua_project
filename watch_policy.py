"""
Watch the robot in MuJoCo's interactive viewer, in real time.

    python3 watch_policy.py              # the full robot chain: boot wiggle -> pump -> learned policy
    python3 watch_policy.py --policy     # the learned policy on its own, from rest (it can't start
                                         # the swing alone any more -- the pump does that on the robot)

The default runs exactly what the robot runs (pi/swing_core.SwingController with pi/policy.npz,
2x air drag, from dead rest), so what you see is what the installation should do. The window title
bar doesn't show the mode; it is printed in the terminal every 5 s.
Needs a display (run it on the Mac, not over ssh). On macOS use `mjpython watch_policy.py`.
"""
import os
import sys
import time

import mujoco
import mujoco.viewer
import numpy as np

sys.path.insert(0, "pi")
sys.path.insert(0, ".")
import config as C
import swing_core as S
import swing_env as se
from swing_env import SwingEnv

SECONDS = 600.0
SLOWMO_FACTOR = 1.0


def main():
    policy_only = "--policy" in sys.argv[1:]
    se.DISTURBANCE_PROB_PER_STEP = 0.0
    env = SwingEnv(episode_seconds=SECONDS + 10)
    obs, _ = env.reset(seed=1)
    env.data.qvel[env.swing_dof] = 0.0
    mujoco.mj_forward(env.model, env.data)
    obs = env._get_obs()
    dt = env.frame_skip * env.model.opt.timestep

    if policy_only:
        from stable_baselines3 import PPO
        from stable_baselines3.common.vec_env import DummyVecEnv, VecNormalize
        model = PPO.load("best_model/best_model")
        vn = VecNormalize.load("best_model/best_vec_normalize.pkl", DummyVecEnv([lambda: SwingEnv()]))
        vn.training = False

        def action(obs, t):
            return model.predict(vn.normalize_obs(obs[None]), deterministic=True)[0][0], "POLICY (alone)"
    else:
        ctl = S.SwingController(S.Policy(os.path.join("pi", "policy.npz")), S.SwingEstimator(), dt, seed=1)
        easing = S.TargetEasing()
        lr, kr = C.LEAN_RANGE_DEG, C.KNEE_RANGE_DEG

        def action(obs, t):
            lean_m, knee_m = np.degrees(obs[2]), np.degrees(obs[4])
            out = easing.apply(ctl.step(obs[1], lean_m, knee_m, knee_m), lean_m, knee_m, knee_m)
            knee = 0.5 * (out["knee_a"] + out["knee_b"])
            a = np.array([2 * (out["lean"] - lr[0]) / (lr[1] - lr[0]) - 1,
                          2 * (knee - kr[0]) / (kr[1] - kr[0]) - 1], dtype=np.float32)
            return a, out["mode"]

    k = 0
    with mujoco.viewer.launch_passive(env.model, env.data) as viewer:
        while viewer.is_running() and k * dt < SECONDS:
            t0 = time.time()
            a, mode = action(obs, k * dt)
            obs, _, term, trunc, info = env.step(a)
            if k % int(5 / dt) == 0:
                print(f"t={k * dt:6.1f}s  {mode:15s}  swing {info['swing_angle_deg']:+6.1f} deg")
            viewer.sync()
            k += 1
            if term or trunc:
                break
            spare = dt * SLOWMO_FACTOR - (time.time() - t0)
            if spare > 0:
                time.sleep(spare)


if __name__ == "__main__":
    main()
