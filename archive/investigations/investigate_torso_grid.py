# HISTORICAL (speedcap90 review, 2026-12-26): written for an older swing_robot.xml; it stops at an
# AssertionError on the current model. Kept for the record (results in BRANCH_NOTES.md / README.md).
import sys, json, os, numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
os.chdir(os.path.dirname(os.path.abspath(__file__)))
import investigate_slow_pumping as F
from multiprocessing import Pool
F.XML = open("swing_robot.xml").read()
OUT = "torso_grid_results.jsonl"
done = set()
if os.path.exists(OUT):
    for l in open(OUT): r=json.loads(l); done.add((r["m"], r["h"]))
masses = [0.5, 1.0, 1.75, 2.5]            # lumped mass (kg); + 0.5 kg structure = torso total
heights = [round(0.03*i, 2) for i in range(13)]   # 0..0.36 m above the hip, 3 cm steps
phs = np.radians(np.arange(0, 360, 45))
def variant(m, h):
    g = (f'<geom type="capsule" fromto="0 0 0  0 0 0.38" size="0.05" rgba="0.8 0.2 0.2 1" mass="0.5"/>\n'
         f'            <geom type="sphere" size="0.04" pos="0 0 {h}" rgba="0.6 0.1 0.1 1" mass="{m}"/>')
    return F.XML.replace(F.TORSO, g)
F.variant = lambda M, h: variant(M - 0.5, h)   # slow_feasibility's variant(M,h) takes TOTAL torso mass
with Pool(2) as p:
    for m in masses:
        for h in heights:
            if (m, h) in done: continue
            key = (m + 0.5, h)
            grid = [(key, a, b, al, r) for a in phs for b in phs for al in (1.0, 0.6) for r in (60, 45)]
            res = p.map(F.run, grid, chunksize=8)
            ok = [r for r in res if r["lean99"] <= F.LIMIT and r["knee99"] <= F.LIMIT]
            b = max(ok, key=lambda r: r["ceil"]) if ok else None
            u = max(res, key=lambda r: r["ceil"])
            okc = sorted(ok, key=lambda r: -r["ceil"])
            rec = dict(m=m, h=h, ceil=b["ceil"] if b else 0.0, reached=b["reached"] if b else None,
                       lean99=b["lean99"] if b else None, knee99=b["knee99"] if b else None,
                       top=[[round(r["ceil"],1), r["reached"]] for r in okc[:10]],
                       n_ok=len(ok), n_hit=sum(1 for r in ok if r["reached"] is not None),
                       n=len(res), uncon=u["ceil"], uncon_lean99=u["lean99"])
            open(OUT, "a").write(json.dumps(rec) + "\n")
            print(rec, flush=True)
