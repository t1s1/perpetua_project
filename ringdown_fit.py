"""
Fit ringdown (free-decay) logs from pi/ringdown.py: how the swing loses energy with the robot held
rigid, split into air drag / viscous / friction, and the simulation air density that reproduces it.

    python3 ringdown_fit.py pi/logs/ringdown_clothed_*.csv pi/logs/ringdown_bare_*.csv
    python3 ringdown_fit.py --selftest        # check the method on simulated ringdowns of known density

For each log:
  * amplitude per half swing = half the peak-to-peak between consecutive turning points of the
    integrated angle (immune to a constant gyro-drift offset), from the release on;
  * loss per half swing dA vs amplitude A fitted as  dA = f + v*A + d*A^2  (A in rad):
      f = friction-like (a fixed bite per swing: pivot, rope/rod bearings),
      v = viscous-like (a fixed fraction: joint damping, flexing),
      d = drag-like (grows with speed squared: air, fabric);
    the printout shows how much of the loss each term makes at 50, 30 and 15 deg;
  * the same ringdown is simulated (swing_env model, joints held at the zero pose, nominal masses,
    released at rest from the measured first amplitude) over a grid of air densities, and the density
    whose amplitude-vs-time curve matches best is reported, with the fit error. That density is the
    number to train with (swing_env DOMAIN_RANDOMIZATION_RANGES air_density, swing_robot.xml
    <option density>) -- currently 2.4 (= 2x real air, our guess for the fabric).
The sim has no pivot friction term, so a large f (friction) can't be matched by density alone; the
printout says so when the sim fit leaves a big residual at small amplitudes.
"""
import csv
import os
import sys

import numpy as np

DENSITIES = (0.0, 0.6, 1.2, 1.8, 2.4, 3.0, 3.6, 4.8, 6.0, 8.0)
MIN_AMP_DEG = 2.0


def amplitudes(t, ang):
    """(times, amplitudes deg) per half swing from the integrated angle, starting at the release."""
    ang = np.asarray(ang, float)
    t = np.asarray(t, float)
    # light smoothing (gyro noise), then turning points
    k = 5
    a = np.convolve(ang, np.ones(k) / k, mode="same")
    d = np.diff(a)
    turn = np.where(np.sign(d[1:]) != np.sign(d[:-1]))[0] + 1
    turn = [i for i in turn if k <= i < len(a) - k]
    # keep alternating max/min only, and require a real excursion between them
    pts = []
    for i in turn:
        if pts and abs(a[i] - a[pts[-1]]) < 0.5:
            if abs(a[i] - np.median(a)) > abs(a[pts[-1]] - np.median(a)):
                pts[-1] = i
            continue
        pts.append(i)
    if len(pts) < 4:
        return np.array([]), np.array([])
    A = np.array([0.5 * abs(a[pts[j + 1]] - a[pts[j]]) for j in range(len(pts) - 1)])
    T = np.array([0.5 * (t[pts[j + 1]] + t[pts[j]]) for j in range(len(pts) - 1)])
    start = int(np.argmax(A))                 # the release: the largest half swing
    A, T = A[start:], T[start:]
    keep = A >= MIN_AMP_DEG
    return T[keep] - T[keep][0], A[keep]


def loss_fit(A_deg):
    A = np.radians(A_deg)
    if len(A) < 6:
        return None
    dA = A[:-1] - A[1:]
    Am = 0.5 * (A[:-1] + A[1:])
    X = np.stack([np.ones_like(Am), Am, Am ** 2], 1)
    coef, *_ = np.linalg.lstsq(X, dA, rcond=None)
    return coef


def describe(coef):
    f, v, d = coef
    out = []
    for deg in (50, 30, 15):
        A = np.radians(deg)
        parts = np.array([f, v * A, d * A * A])
        tot = parts.sum()
        if tot <= 0:
            out.append(f"{deg} deg: (no net loss fitted)")
            continue
        pc = 100 * np.clip(parts, 0, None) / max(np.clip(parts, 0, None).sum(), 1e-12)
        out.append(f"{deg} deg: loses {np.degrees(tot):.2f} deg/half-swing -- drag {pc[2]:.0f}%, "
                   f"viscous {pc[1]:.0f}%, friction {pc[0]:.0f}%")
    return out


def sim_ringdown(a0_deg, density, seconds, damping_scale=1.0):
    import mujoco
    import swing_env as se
    se.DISTURBANCE_PROB_PER_STEP = 0.0
    env = se.SwingEnv(episode_seconds=seconds + 10)
    env.reset(seed=0)
    env.model.opt.density = density
    env.model.dof_damping[env.swing_dof] *= damping_scale
    env.data.qpos[:] = 0.0
    env.data.qvel[:] = 0.0
    env.data.qpos[env.swing_qpos] = np.radians(a0_deg)
    env.lean_cmd, env.knee_cmd = 0.0, 0.0
    env.data.ctrl[env.lean_act] = 0.0
    env.data.ctrl[env.knee_act] = 0.0
    mujoco.mj_forward(env.model, env.data)

    def act(rng, x):
        return 2.0 * (x - rng[0]) / (rng[1] - rng[0]) - 1.0
    a = np.array([act(env.lean_ctrl_range, 0.0), act(env.knee_ctrl_range, 0.0)], dtype=np.float32)
    dt = env.frame_skip * env.model.opt.timestep
    t, ang = [], []
    for k in range(int(seconds / dt)):
        _, _, term, trunc, info = env.step(a)
        t.append(k * dt)
        ang.append(info["swing_angle_deg"])
        if term or trunc:
            break
    return np.array(t), np.array(ang)


def curve_error(T_meas, A_meas, T_sim, A_sim):
    """RMS difference (deg) between the measured amplitudes and the sim's at the same times."""
    if len(T_sim) < 2:
        return np.inf
    A_at = np.interp(T_meas, T_sim, A_sim, right=0.0)
    return float(np.sqrt(np.mean((A_at - A_meas) ** 2)))


def _density_error(T, A, rho, seconds):
    # release a little higher, then line the sim's curve up where it passes the measured first
    # amplitude (the first measured half swing has already lost a bit)
    for extra in (3.0, 8.0, 15.0):
        ts, angs = sim_ringdown(float(A[0]) + extra, rho, seconds + 10.0)
        Ts, As = amplitudes(ts, angs)
        if len(As) >= 2 and As[0] >= A[0]:
            break
    else:
        return np.inf
    j = int(np.argmax(As <= A[0])) if np.any(As <= A[0]) else len(As) - 1
    t0 = np.interp(A[0], [As[j], As[j - 1]], [Ts[j], Ts[j - 1]]) if j > 0 else Ts[0]
    return curve_error(T, A, Ts - t0, As)


def match_density(T, A):
    """Coarse grid over DENSITIES, then a 0.1-step grid between the best point's neighbours."""
    seconds = float(T[-1]) + 10.0
    errs = np.array([_density_error(T, A, rho, seconds) for rho in DENSITIES])
    i = int(np.argmin(errs))
    lo = DENSITIES[max(i - 1, 0)]
    hi = DENSITIES[min(i + 1, len(DENSITIES) - 1)]
    fine = np.round(np.arange(lo, hi + 1e-9, 0.1), 2)
    fe = np.array([_density_error(T, A, rho, seconds) for rho in fine])
    return float(fine[int(np.argmin(fe))]), errs, float(fe.min())


def read_log(path):
    t, ang, lean = [], [], []
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            t.append(float(r["t"]))
            ang.append(float(r["angle_deg"]))
            if r.get("lean_deg"):
                lean.append(float(r["lean_deg"]))
    return np.array(t), np.array(ang), np.array(lean)


def report(name, T, A, lean=None):
    print(f"\n== {name}")
    if len(A) < 6:
        print("   too few half swings after the release (need >= 6) -- was it released from high enough?")
        return None
    print(f"   released at {A[0]:.1f} deg; {len(A)} half swings over {T[-1]:.0f} s down to {A[-1]:.1f} deg")
    if lean is not None and len(lean):
        print(f"   lean held at {lean.min():+.1f}..{lean.max():+.1f} deg (should stay within ~1 deg of 0)")
    coef = loss_fit(A)
    if coef is not None:
        for line in describe(coef):
            print("   " + line)
    best, errs, best_err = match_density(T, A)
    print("   sim match by air density (RMS amplitude error, deg): " +
          ", ".join(f"{r:g}: {e:.2f}" for r, e in zip(DENSITIES, errs)))
    print(f"   -> best-matching sim air density ~{best:.2f} kg/m^3 (real air 1.2; we train at 2.4), "
          f"fit error {best_err:.2f} deg")
    if best_err > 1.5:
        print("   !! the sim can't match this decay well with air density alone -- likely pivot friction "
              "(see the friction share above), which the sim doesn't model")
    return best


def selftest():
    print("selftest: simulated ringdowns at known densities, analysed as if they were robot logs")
    for rho in (1.2, 3.0):
        t, ang = sim_ringdown(55.0, rho, 240.0)
        ang = ang + 0.002 * t + np.random.default_rng(0).normal(0, 0.05, len(t))   # drift + noise
        T, A = amplitudes(t, ang)
        best = report(f"sim, true density {rho}", T, A)
        print(f"   (true {rho}, recovered {best:.2f})")


def main():
    args = [a if a.startswith("--") else os.path.abspath(a) for a in sys.argv[1:]]
    if not args:
        sys.exit(__doc__)
    os.chdir(os.path.dirname(os.path.abspath(__file__)))   # swing_env reads swing_robot.xml from here
    if args[0] == "--selftest":
        selftest()
        return
    results = {}
    for p in args:
        t, ang, lean = read_log(p)
        T, A = amplitudes(t, ang)
        results[p] = report(p, T, A, lean)
    got = [v for v in results.values() if v is not None]
    if len(got) > 1:
        print(f"\nAll logs: best-matching density {min(got):.2f}-{max(got):.2f} kg/m^3, mean {np.mean(got):.2f}")


if __name__ == "__main__":
    main()
