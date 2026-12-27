"""
Choose best_model/ by the FULL Pi chain (boot -> pump -> policy), not by the policy alone.
Run by auto_train.py after train.py each round (or by hand: python3 promote_by_chain.py).

chaintrain: considers EVERY checkpoint from this round, not just the one candidate train.py's
policy-alone EvalCallback picked:
  1. screen: every checkpoint in this round's folder (checkpoints/LATEST_ROUND.txt) plus
     best_model_candidate/, SCREEN_RUNS varied chain runs each (seeds SCREEN_SEED_BASE+1..);
  2. confirm: the CONFIRM_TOP best screened, and the current best_model/, PROMOTE_RUNS varied
     runs each (seeds PROMOTE_SEED_BASE+1..). best_model/ is re-scored every time, since a stored
     score goes stale when the code, config or machine changes;
  3. promote the best confirmed one only if its ramp score (mean time to 55 deg, never = 300 s)
     beats best_model's by at least PROMOTE_MARGIN_S and it had no faults. The old best_model/ is
     backed up first, and pi/policy.npz is re-exported.
None of these seeds are evaluate.py's gating seeds (3001-3008), so the gating score stays an
unbiased read of whatever gets promoted. Runs in parallel on up to WORKERS cores.
"""
import glob
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import time
from multiprocessing import Pool

BEST_DIR = "best_model"
CANDIDATE_DIR = "best_model_candidate"
LATEST_ROUND_FILE = os.path.join("checkpoints", "LATEST_ROUND.txt")
SCREEN_RUNS = 4
SCREEN_SEED_BASE = 6000
CONFIRM_TOP = 3
PROMOTE_RUNS = 16
PROMOTE_SEED_BASE = 5000
PROMOTE_MARGIN_S = 5.0    # 16-run scores carry several seconds of noise; don't churn best_model on it
WORKERS = max(1, min(4, (os.cpu_count() or 2)))
SCORE_FILE = os.path.join(BEST_DIR, "chain_score.json")


def _hash(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()[:16]


def _score_job(args):
    """One varied chain run for one model (a worker process)."""
    zip_path, pkl_path, seed_base, i = args
    import evaluate as E
    from stable_baselines3 import PPO
    m = PPO.load(zip_path)
    # runs=1 with seed_base shifted by i - 1 gives run seed seed_base + i, as in a runs=N call
    r = E.run_chain(m, pkl_path, runs=1, varied=True, seed_base=seed_base + i - 1)
    return zip_path, r["ramp"], r["n55"], r["faults"]


def score_many(models, runs, seed_base, pool):
    """models: list of (zip, pkl). Returns {zip: dict(ramp, n55, faults)} over `runs` varied runs."""
    jobs = [(z, p, seed_base, i) for z, p in models for i in range(1, runs + 1)]
    acc = {}
    for z, ramp, n55, faults in pool.imap_unordered(_score_job, jobs):
        a = acc.setdefault(z, dict(ramp=0.0, n55=0, faults=0))
        a["ramp"] += ramp / runs
        a["n55"] += n55
        a["faults"] += faults
    return acc


def round_checkpoints():
    try:
        d = open(LATEST_ROUND_FILE).read().strip()
    except OSError:
        return []
    out = []
    for z in glob.glob(os.path.join(d, "swing_ppo_*_steps.zip")):
        m = re.search(r"swing_ppo_(\d+)_steps\.zip$", z)
        if not m:
            continue
        p = os.path.join(d, f"swing_ppo_vecnormalize_{m.group(1)}_steps.pkl")
        if os.path.exists(p):
            out.append((z, p))
    return sorted(out)


def main():
    cands = round_checkpoints()
    cz, cp = os.path.join(CANDIDATE_DIR, "best_model.zip"), os.path.join(CANDIDATE_DIR, "best_vec_normalize.pkl")
    if os.path.exists(cz) and os.path.exists(cp):
        cands.append((cz, cp))
    bz, bp = os.path.join(BEST_DIR, "best_model.zip"), os.path.join(BEST_DIR, "best_vec_normalize.pkl")
    have_best = os.path.exists(bz) and os.path.exists(bp)
    seen = {_hash(bz)} if have_best else set()
    uniq = []
    for c in cands:                      # drop best_model itself and duplicates (candidate = a checkpoint)
        h = _hash(c[0])
        if h not in seen:
            seen.add(h)
            uniq.append(c)
    cands = uniq
    if not cands:
        print("promote_by_chain: no new checkpoints or candidate this round -- best_model/ unchanged.")
        return
    t0 = time.time()
    with Pool(WORKERS) as pool:
        if len(cands) > CONFIRM_TOP:
            s = score_many(cands, SCREEN_RUNS, SCREEN_SEED_BASE, pool)
            ranked = sorted(cands, key=lambda c: (s[c[0]]["faults"] > 0, s[c[0]]["ramp"]))
            print(f"promote_by_chain: screened {len(cands)} models on {SCREEN_RUNS} varied runs each; top "
                  f"{CONFIRM_TOP}: " + ", ".join(f"{os.path.basename(c[0])} {s[c[0]]['ramp']:.0f} s"
                                                for c in ranked[:CONFIRM_TOP]))
            finalists = ranked[:CONFIRM_TOP]
        else:
            finalists = cands
        conf = score_many(finalists + ([(bz, bp)] if have_best else []), PROMOTE_RUNS, PROMOTE_SEED_BASE, pool)
    win = min(finalists, key=lambda c: (conf[c[0]]["faults"] > 0, conf[c[0]]["ramp"]))
    w = conf[win[0]]
    b = conf.get(bz) if have_best else None
    print(f"promote_by_chain ({PROMOTE_RUNS} varied runs, {time.time() - t0:.0f} s): best this round "
          f"{win[0]} ramp {w['ramp']:.0f} s ({w['n55']}/{PROMOTE_RUNS} reach 55, faults {w['faults']}) vs best_model "
          f"{'none' if b is None else format(b['ramp'], '.0f') + ' s'}")
    if b is not None:
        json.dump(dict(hash=_hash(bz), runs=PROMOTE_RUNS, seed_base=PROMOTE_SEED_BASE, **b), open(SCORE_FILE, "w"))
    if w["faults"] > 0 or (b is not None and w["ramp"] > b["ramp"] - PROMOTE_MARGIN_S):
        print(f"  -> keeping best_model/ (a promotion needs >= {PROMOTE_MARGIN_S:.0f} s better and no faults).")
        return
    if have_best:
        bak = f"best_model_backup_{time.strftime('%Y%m%dT%H%M%S')}"
        shutil.copytree(BEST_DIR, bak)
        print(f"  -> promoting {win[0]} (old best_model/ backed up to {bak}/).")
    os.makedirs(BEST_DIR, exist_ok=True)
    shutil.copy2(win[0], bz)
    shutil.copy2(win[1], bp)
    json.dump(dict(hash=_hash(bz), runs=PROMOTE_RUNS, seed_base=PROMOTE_SEED_BASE, source=win[0], **w),
              open(SCORE_FILE, "w"))
    r = subprocess.run([sys.executable, os.path.join("pi", "export_policy.py")])
    if r.returncode != 0:
        print("!! pi/export_policy.py FAILED -- pi/policy.npz is still the OLD policy. Export it by hand "
              "before any robot run.")
        sys.exit(1)   # review 3: stop auto_train rather than carry on with a stale robot policy
    else:
        print("  -> pi/policy.npz re-exported from the new best_model/.")


if __name__ == "__main__":
    main()
