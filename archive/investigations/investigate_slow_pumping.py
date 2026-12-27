# HISTORICAL (speedcap90 review, 2026-12-26): written for an older swing_robot.xml; it stops at an
# AssertionError on the current model. Kept for the record (results in BRANCH_NOTES.md / README.md).
"""Run from the project root: python investigate_slow_pumping.py '["base", [3.0, 0.06]]'  (keys: "base" or [torso_kg, CoM_height_m]).
Can the robot pump to 67.5 deg with ACTUAL lean/knee speed held near 90 deg/s?
Phase-keyed bang-bang pump (lean + knee), commanded targets slew-limited; search
phase offsets, lean amplitude and command rate; keep only runs whose actual joint
speed p99 (max over physics substeps, second half) is <= LIMIT. Vary torso mass
and torso CoM height (structure capsule 0.5 kg + lumped mass at height h)."""
import sys, json, numpy as np, mujoco
from multiprocessing import Pool
XML = open("swing_robot.xml").read()
TORSO = '''            <geom type="capsule" fromto="0 0 0  0 0 0.38" size="0.05"
                  rgba="0.8 0.2 0.2 1" mass="3.0"/>'''
assert XML.count(TORSO) == 1
LIMIT = 95.0; SECONDS = 360.0
def variant(M, h):
    if M is None: return XML
    g = (f'<geom type="capsule" fromto="0 0 0  0 0 0.38" size="0.05" rgba="0.8 0.2 0.2 1" mass="0.5"/>\n'
         f'            <geom type="sphere" size="0.06" pos="0 0 {h}" rgba="0.6 0.1 0.1 1" mass="{M-0.5}"/>')
    return XML.replace(TORSO, g)
_models = {}
def run(args):
    key, phl, phk, al, rate = args
    if key not in _models: _models[key] = mujoco.MjModel.from_xml_string(variant(*key) if key != "base" else XML)
    m = _models[key]; d = mujoco.MjData(m); fs = 4; dt = m.opt.timestep*fs; n = int(SECONDS/dt)
    sd=m.joint("swing_hinge").dofadr[0]; sq=m.joint("swing_hinge").qposadr[0]
    ld=m.joint("lean_hinge").dofadr[0]; kd=m.joint("knee_hinge").dofadr[0]
    la=m.actuator("lean_motor").id; ka=m.actuator("knee_motor").id
    lr=m.actuator_ctrlrange[la]; kr=m.actuator_ctrlrange[ka]
    lmid=(lr[0]+lr[1])/2; lh=(lr[1]-lr[0])/2; kmid=(kr[0]+kr[1])/2; kh=(kr[1]-kr[0])/2
    stp=np.radians(rate)*dt; w=2*np.pi/2.9
    d.qvel[sd]=0.05; mujoco.mj_forward(m,d); lc=kc=0.0
    prev=d.qvel[sd]; ext=[]; reached=None; LS=[]; KS=[]
    for i in range(n):
        ph=np.arctan2(-d.qvel[sd]/w, d.qpos[sq])
        lt=lmid+al*lh*np.sign(np.sin(ph+phl)); kt=kmid+kh*np.sign(np.sin(ph+phk))
        lc+=np.clip(lt-lc,-stp,stp); kc+=np.clip(kt-kc,-stp,stp)
        d.ctrl[la]=lc; d.ctrl[ka]=kc; lm=km=0.0
        for _ in range(fs):
            mujoco.mj_step(m,d); lm=max(lm,abs(d.qvel[ld])); km=max(km,abs(d.qvel[kd]))
        if i > n//2: LS.append(lm); KS.append(km)
        v=d.qvel[sd]
        if prev!=0 and (prev>0)!=(v>0):
            ext.append(abs(np.degrees(d.qpos[sq])))
            if reached is None and ext[-1]>=67.5: reached=round(i*dt)
        prev=v
    tail=ext[int(len(ext)*.8):]
    return dict(key=key, phl=round(np.degrees(phl)), phk=round(np.degrees(phk)), al=al, rate=rate,
                ceil=float(np.mean(tail)) if tail else 0.0, reached=reached,
                lean99=float(np.degrees(np.percentile(LS,99))), knee99=float(np.degrees(np.percentile(KS,99))))
if __name__ == "__main__":
    keys = json.loads(sys.argv[1])
    keys = [k if k=="base" else tuple(k) for k in keys]
    phs = np.radians(np.arange(0,360,45))
    grid = [(k,a,b,al,r) for k in keys for a in phs for b in phs for al in (1.0,0.6) for r in (90,60,45)]
    with Pool(2) as p: res = p.map(run, grid, chunksize=8)
    for k in keys:
        R=[r for r in res if r["key"]==k]
        ok=[r for r in R if r["lean99"]<=LIMIT and r["knee99"]<=LIMIT]
        best=max(R,key=lambda r:r["ceil"]); bok=max(ok,key=lambda r:r["ceil"]) if ok else None
        print(f"{str(k):>14}: unconstrained best {best['ceil']:.0f} deg (lean p99 {best['lean99']:.0f}) | "
              + (f"speed<= {LIMIT:.0f}: best {bok['ceil']:.0f} deg, 67.5 at {bok['reached']} s, lean/knee p99 {bok['lean99']:.0f}/{bok['knee99']:.0f}, rate {bok['rate']} amp {bok['al']}" if bok else "no run met the speed limit"), flush=True)
