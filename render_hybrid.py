"""Render a video of the full Pi control chain (boot wiggle -> hand-timed pump -> learned policy) in the sim.
Run from the project root after exporting a policy to pi/policy.npz:  python render_hybrid.py [seconds] [out.mp4]
Needs opencv-python and ffmpeg. 2x air drag (the nominal model), dead rest start, real-time 25 fps."""
import os, sys, subprocess, numpy as np, cv2
os.environ.setdefault("MUJOCO_GL", "egl" if sys.platform.startswith("linux") else "glfw")
sys.path.insert(0,"pi"); sys.path.insert(0,".")
import mujoco, config as C, swing_core as S
from swing_env import SwingEnv
SECS=float(sys.argv[1]) if len(sys.argv)>1 else 240.0; OUT=sys.argv[2] if len(sys.argv)>2 else "hybrid_run.mp4"
x=open('swing_robot.xml').read().replace('<worldbody>','<visual><global offwidth="1280" offheight="720"/><headlight ambient="0.35 0.35 0.35" diffuse="0.55 0.55 0.55"/></visual>\n<worldbody>',1)
open('_render.xml','w').write(x)
env=SwingEnv(xml_path='_render.xml', episode_seconds=SECS+10); obs,_=env.reset(seed=1)
env.data.qvel[env.swing_dof]=0.0; mujoco.mj_forward(env.model,env.data); obs=env._get_obs()
dt=env.frame_skip*env.model.opt.timestep
pol=S.Policy("pi/policy.npz"); est=S.SwingEstimator(); ctl=S.SwingController(pol,est,dt,seed=3); eas=S.TargetEasing()
W,H=960,540; r=mujoco.Renderer(env.model,H,W); cam=mujoco.MjvCamera(); cam.type=mujoco.mjtCamera.mjCAMERA_FREE
cam.lookat[:]=[0,0,1.9]; cam.distance=4.6; cam.azimuth=90; cam.elevation=-4
ff=subprocess.Popen(["ffmpeg","-loglevel","error","-y","-f","rawvideo","-pix_fmt","rgb24","-s",f"{W}x{H}","-r","25","-i","-",
                     "-c:v","libx264","-preset","veryfast","-crf","23","-pix_fmt","yuv420p",OUT],stdin=subprocess.PIPE)
lr,kr=C.LEAN_RANGE_DEG,C.KNEE_RANGE_DEG
NAMES={"BOOT":"starting wiggle","PUMP":"hand-timed pump","POLICY":"learned policy"}
peak=0.0; t30=None; marks={}
for k in range(int(SECS/dt)):
    out=eas.apply(ctl.step(obs[1], np.degrees(obs[2]), np.degrees(obs[4]), np.degrees(obs[4])), np.degrees(obs[2]), np.degrees(obs[4]), np.degrees(obs[4]))
    lean=out["lean"]; knee=0.5*(out["knee_a"]+out["knee_b"])
    a=np.array([2*(lean-lr[0])/(lr[1]-lr[0])-1, 2*(knee-kr[0])/(kr[1]-kr[0])-1],dtype=np.float32)
    obs,_,te,tr,info=env.step(a); ang=info["swing_angle_deg"]; peak=max(peak,abs(ang)); t=(k+1)*dt
    marks.setdefault(out["mode"], t)
    if t30 is None and abs(ang)>=30: t30=t
    if k%2==0:
        r.update_scene(env.data,cam); img=np.ascontiguousarray(r.render()[:,:,::-1])
        cv2.rectangle(img,(0,0),(W,62),(20,20,20),-1)
        cv2.putText(img,f"t = {t:5.1f} s",(18,40),cv2.FONT_HERSHEY_SIMPLEX,1.0,(235,235,235),2,cv2.LINE_AA)
        cv2.putText(img,NAMES.get(out["mode"],out["mode"]),(230,40),cv2.FONT_HERSHEY_SIMPLEX,1.0,(80,180,255) if out["mode"]!="POLICY" else (120,230,120),2,cv2.LINE_AA)
        cv2.putText(img,f"swing {ang:+5.1f} deg   peak {peak:4.1f}",(560,40),cv2.FONT_HERSHEY_SIMPLEX,0.85,(235,235,235),2,cv2.LINE_AA)
        if t30: cv2.putText(img,f"clearly swinging at {t30:.0f} s",(18,H-20),cv2.FONT_HERSHEY_SIMPLEX,0.8,(200,200,200),2,cv2.LINE_AA)
        cv2.putText(img,"simulation, 2x air drag, joints capped at 90 deg/s",(W-560,H-20),cv2.FONT_HERSHEY_SIMPLEX,0.6,(150,150,150),1,cv2.LINE_AA)
        ff.stdin.write(img[:,:,::-1].tobytes())
    if te or tr: break
ff.stdin.close(); ff.wait()
print("modes started at", {k:round(v,1) for k,v in marks.items()}, "| 30 deg at", t30, "| peak", round(peak,1))
