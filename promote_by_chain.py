"""
speedcap90 review: choose best_model/ by the FULL Pi chain (boot -> pump -> policy), not by the
policy alone. Run by auto_train.py after train.py each round (or by hand: python3 promote_by_chain.py).

Scores the round's candidate (best_model_candidate/, written by train.py's EvalCallback) and the
current best_model/ (re-scored every time: a cached score goes stale when the code, config or
machine changes) on PROMOTE_RUNS varied chain runs -- seeds of their own, NOT evaluate.py's gating
seeds, so the gating score stays an unbiased read of whatever gets promoted. Lower ramp score
(mean time to 55 deg, never = 300 s) wins; the old best_model/ is backed up first, and after a
promotion pi/policy.npz is re-exported so the robot's policy matches best_model/. The scores are
written to best_model/chain_score.json for reference only.
"""
import hashlib
import json
import os
import shutil
import subprocess
import sys
import time

from stable_baselines3 import PPO

import evaluate as E

BEST_DIR = "best_model"
CANDIDATE_DIR = "best_model_candidate"
PROMOTE_RUNS = 16
PROMOTE_SEED_BASE = 5000
SCORE_FILE = os.path.join(BEST_DIR, "chain_score.json")


def _hash(path):
    return hashlib.sha256(open(path, "rb").read()).hexdigest()[:16]


def score(d):
    m = PPO.load(os.path.join(d, "best_model.zip"))
    return E.run_chain(m, os.path.join(d, "best_vec_normalize.pkl"), runs=PROMOTE_RUNS,
                       varied=True, seed_base=PROMOTE_SEED_BASE)


def main():
    cz = os.path.join(CANDIDATE_DIR, "best_model.zip")
    if not (os.path.exists(cz) and os.path.exists(os.path.join(CANDIDATE_DIR, "best_vec_normalize.pkl"))):
        print("promote_by_chain: no candidate this round -- best_model/ unchanged.")
        return
    bz = os.path.join(BEST_DIR, "best_model.zip")
    if os.path.exists(bz) and _hash(bz) == _hash(cz):
        print("promote_by_chain: candidate is already best_model/ -- unchanged.")
        return
    best = None
    if os.path.exists(bz):
        if True:
            r = score(BEST_DIR)
            best = dict(hash=_hash(bz), runs=PROMOTE_RUNS, seed_base=PROMOTE_SEED_BASE, ramp=r["ramp"],
                        n55=r["n55"], faults=r["faults"])
    cand = score(CANDIDATE_DIR)
    print(f"promote_by_chain ({PROMOTE_RUNS} varied chain runs): candidate ramp {cand['ramp']:.0f} s "
          f"({cand['n55']}/{PROMOTE_RUNS} reach 55, faults {cand['faults']}) vs best_model "
          f"{'none' if best is None else format(best['ramp'], '.0f') + ' s'}")
    if best is not None and (cand["faults"] > 0 or cand["ramp"] >= best["ramp"]):
        print("  -> keeping best_model/.")
        json.dump(best, open(SCORE_FILE, "w"))
        return
    if os.path.exists(bz):
        bak = f"best_model_backup_{time.strftime('%Y%m%dT%H%M%S')}"
        shutil.copytree(BEST_DIR, bak)
        print(f"  -> promoting the candidate (old best_model/ backed up to {bak}/).")
    os.makedirs(BEST_DIR, exist_ok=True)
    for name in ("best_model.zip", "best_vec_normalize.pkl"):
        shutil.copy2(os.path.join(CANDIDATE_DIR, name), os.path.join(BEST_DIR, name))
    json.dump(dict(hash=_hash(bz), runs=PROMOTE_RUNS, seed_base=PROMOTE_SEED_BASE, ramp=cand["ramp"],
                   n55=cand["n55"], faults=cand["faults"]), open(SCORE_FILE, "w"))
    r = subprocess.run([sys.executable, os.path.join("pi", "export_policy.py")])
    if r.returncode != 0:
        print("!! pi/export_policy.py FAILED -- pi/policy.npz is still the OLD policy. Export it by hand "
              "before any robot run.")
    else:
        print("  -> pi/policy.npz re-exported from the new best_model/.")


if __name__ == "__main__":
    main()
