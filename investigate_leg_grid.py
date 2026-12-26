# HISTORICAL (speedcap90 review, 2026-12-26): written for an older swing_robot.xml; it stops at an
# AssertionError on the current model. Kept for the record (results in BRANCH_NOTES.md / README.md).
import sys, json, os, numpy as np
os.chdir(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0, os.getcwd())
import investigate_slow_pumping as F
from multiprocessing import Pool
X = open("swing_robot.xml").read()
LEG = '''<geom name="leg_mass" type="sphere" size="0.05" pos="0 0 -0.30"
                  rgba="0.2 0.2 0.8 1" mass="1.5"/>'''
HEAD = 'rgba="0.9 0.7 0.6 1" mass="0.4"'
assert X.count(LEG) == 1 and X.count(HEAD) == 1 and X.count(F.TORSO) == 1
X = X.replace(HEAD, 'rgba="0.9 0.7 0.6 1" mass="0.2"').replace(F.TORSO,
    '<geom type="capsule" fromto="0 0 0  0 0 0.38" size="0.05" rgba="0.8 0.2 0.2 1" mass="0.5"/>\n'
    '            <geom type="sphere" size="0.04" pos="0 0 0.24" mass="0.75"/>')
def variant(m, d):
    return X.replace(LEG, f'<geom name="leg_mass" type="sphere" size="0.05" pos="0 0 -{d}" rgba="0.2 0.2 0.8 1" mass="{m}"/>')
F.variant = variant
OUT = "leg_grid_results.jsonl"
done = set()
if os.path.exists(OUT):
    for l in open(OUT): r = json.loads(l); done.add((r["m"], r["d"]))
phs = np.radians(np.arange(0, 360, 45))
with Pool(2) as p:
    for m in [1.0, 0.5, 0.75, 1.5]:
        for d in [0.20, 0.10, 0.15, 0.25, 0.30]:
            if (m, d) in done: continue
            key = (m, d)
            res = p.map(F.run, [(key, a, b, al, r) for a in phs for b in phs for al in (1.0, 0.6) for r in (60, 45)], chunksize=8)
            ok = sorted([r for r in res if r["lean99"] <= F.LIMIT and r["knee99"] <= F.LIMIT], key=lambda r: -r["ceil"])
            hits = [r for r in ok if r["reached"] is not None]
            rec = dict(m=m, d=d, n_ok=len(ok), n_hit=len(hits), top=[[round(r["ceil"], 1), r["reached"]] for r in ok[:10]],
                       best_knee99=ok[0]["knee99"] if ok else None, uncon=max(r["ceil"] for r in res))
            open(OUT, "a").write(json.dumps(rec) + "\n"); print(rec, flush=True)
