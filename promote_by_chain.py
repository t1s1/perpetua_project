"""
speedcap90 review: choose best_model/ by the FULL Pi chain (boot -> pump -> policy), not by the
policy alone. Run by auto_train.py after train.py each round (or by hand: python3 promote_by_chain.py).

Scores the round's candidate (best_model_candidate/, written by train.py's EvalCallback) and the
current best_model/ on PROMOTE_RUNS varied chain runs -- seeds of their own, NOT evaluate.py's gating
seeds, so the gating score stays an unbiased read of whatever gets promoted. Lower ramp score
(mean time to 55 deg, never = 300 s) wins; the old best_model/ is backed up first. best_model's
score is cached in best_model/chain_score.json (keyed by the model file's hash).
"""
import hashlib
import json
import os
import shutil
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
        try:
            cached = json.load(open(SCORE_FILE))
            if cached.get("hash") == _hash(bz) and cached.get("runs") == PROMOTE_RUNS \
                    and cached.get("seed_base") == PROMOTE_SEED_BASE:
                best = cached
        except (OSError, ValueError):
            pass
        if best is None:
            r = score(BEST_DIR)
            best = dict(hash=_hash(bz), runs=PROMOTE_RUNS, seed_base=PROMOTE_SEED_BASE, ramp=r["ramp"],
                        n55=r["n55"], faults=r["faults"])
    cand = score(CANDIDATE_DIR)
    print(f"promote_by_chain ({PROMOTE_RUNS} varied chain runs): candidate ramp {cand['ramp']:.0f} s "
          f"({cand['n55']}/{PROMOTE_RUNS} reach 55, faults {cand['faults']}) vs best_model "
          f"{'none' if best is None else format(best['ramp'], '.0f') + ' s'}")
    if best is not None and (cand["faults"] > 0 or cand["ramp"] >= best["ramp"]):
        print("  -> keeping best_model/.")
        if not os.path.exists(SCORE_FILE) or json.load(open(SCORE_FILE)).get("hash") != best["hash"]:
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


if __name__ == "__main__":
    main()
