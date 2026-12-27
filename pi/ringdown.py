"""
Ringdown (free-decay) test: measure how fast the swing loses energy with the robot held RIGID, so the
air drag (fabric!) and pivot friction can be measured and the simulation's air density set from it.

    python3 ringdown.py clothed          # the word is just a label in the log file name
    python3 ringdown.py bare

What it does:
  1. Torque on, moves lean and both knees to the zero pose (hand on the torso, as hold_zero.py) and
     HOLDS it for the whole test. Nothing here pumps the swing.
  2. Gyro calibration: keep the swing completely still for ~5 s when asked.
  3. Logging (50 Hz) starts. Pull the swing back to ~50-60 deg (higher = more drag signal), hold it
     still for a moment, and let go cleanly -- no push, no flick. Then stay clear.
  4. It stops by itself once the swing has been released and has decayed below STOP_DEG for 20 s
     (usually a few minutes), or on Ctrl+C. Either way the log is kept and the servos relax at the end
     (the torso then drops onto the cord stop -- be near it).

Do 2-3 releases per condition (run it again each time), clothed and bare. Then, on the Mac, from the
project folder:   python3 ringdown_fit.py pi/logs/ringdown_*.csv
(copy the logs over first). The fit separates drag, viscous and friction losses and finds the sim air
density that reproduces your decay.

Log columns: t (s), rate_rad_s (gyro about the swing axis, GYRO_SIGN applied, bias removed),
angle_deg (integrated; drifts slowly -- the fit uses peak-to-peak, which ignores a constant offset),
lean_deg, knee_a_deg, knee_b_deg (servo readings, every 0.5 s, blank otherwise: to check the body
really stayed rigid).
"""
import csv
import math
import os
import signal
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import ensure_venv
ensure_venv.ensure("scservo_sdk")
import config as C
import swing_core as S
from hardware import BusError, REG_TEMP, Imu, ServoBus

IDS = [C.ID_LEAN, C.ID_KNEE_A, C.ID_KNEE_B]
SPEED, ACC = 400, 20                   # same gentle move as run_swing.py's start-up
HZ = C.CONTROL_HZ
CAL_S = 5.0
CAL_MAX_RATE_DPS = 1.0                 # calibration refused if the swing moves more than this
RELEASED_DEG = 15.0                    # the swing counts as released once it has swung past this ...
STOP_DEG = 2.0                         # ... and the test ends when the peak stays under this for STOP_QUIET_S
STOP_QUIET_S = 20.0
MAX_S = 900.0


def main():
    tag = sys.argv[1] if len(sys.argv) > 1 else "test"
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    os.makedirs(os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs"), exist_ok=True)
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "logs",
                        time.strftime(f"ringdown_{tag}_%Y%m%d_%H%M%S.csv"))
    bus, imu = ServoBus(IDS), Imu()
    logf = None
    try:
        for i in IDS:
            if bus.ping(i) is None:
                raise BusError(f"servo id {i} does not answer")
        for i in IDS:
            bus.torque(i, False)
            bus.set_torque_limit(i, C.TORQUE_LIMIT_LEAN if i == C.ID_LEAN else C.TORQUE_LIMIT_KNEE)
        bus.write_goals(bus.read_positions(), SPEED, ACC)         # goal = where it is, so torque-on doesn't jump
        for i in IDS:
            bus.torque(i, True)
        zero = {C.ID_LEAN: S.lean_deg_to_raw(0.0), C.ID_KNEE_A: S.knee_deg_to_raw(0.0), C.ID_KNEE_B: S.knee_deg_to_raw(0.0)}
        print("moving to the zero pose (hand on the torso) ...")
        bus.write_goals(zero, SPEED, ACC)
        t0 = time.time()
        while time.time() - t0 < 10.0:
            p = bus.read_positions()
            if all(abs(p[i] - zero[i]) < 12 for i in IDS):
                break
            time.sleep(0.1)
        else:
            raise BusError(f"did not reach the zero pose in 10 s: at {p}, wanted {zero}")

        input(f"Holding the zero pose. Make sure the swing is completely STILL, then press Enter "
              f"(gyro calibration, {CAL_S:.0f} s) ...")
        rates = []
        while True:
            rates.clear()
            t_end = time.perf_counter() + CAL_S
            while time.perf_counter() < t_end:
                rates.append(C.GYRO_SIGN * imu.read_gyro_rad_s())
                time.sleep(1.0 / HZ)
            bias = sum(rates) / len(rates)
            spread = max(abs(r - bias) for r in rates)
            if math.degrees(spread) <= CAL_MAX_RATE_DPS:
                break
            print(f"  the swing moved during calibration ({math.degrees(spread):.2f} deg/s) -- steady it and wait ...")
            time.sleep(2.0)
        print(f"gyro bias {math.degrees(bias):+.3f} deg/s.")
        print(f"LOGGING. Pull the swing back to ~50-60 deg, hold it still a moment, and let go cleanly. "
              f"Stops by itself once it has decayed below {STOP_DEG:.0f} deg (or Ctrl+C).")

        logf = open(path, "w", newline="")
        log = csv.writer(logf)
        log.writerow(["t", "rate_rad_s", "angle_deg", "lean_deg", "knee_a_deg", "knee_b_deg"])
        dt = 1.0 / HZ
        angle, released, quiet_s, win = 0.0, False, 0.0, []
        t_start = time.perf_counter()
        k = 0
        while True:
            t_next = t_start + (k + 1) * dt
            r = C.GYRO_SIGN * imu.read_gyro_rad_s() - bias
            angle += math.degrees(r) * dt
            row = [f"{k * dt:.2f}", f"{r:.5f}", f"{angle:.3f}", "", "", ""]
            if k % (HZ // 2) == 0:
                p = bus.read_positions()
                row[3:] = [f"{S.raw_to_lean_deg(p[C.ID_LEAN]):.1f}", f"{S.raw_to_knee_deg(p[C.ID_KNEE_A]):.1f}",
                           f"{S.raw_to_knee_deg(p[C.ID_KNEE_B]):.1f}"]
            log.writerow(row)
            win.append(angle)
            if len(win) > int(5.0 / dt):
                win.pop(0)
            amp = 0.5 * (max(win) - min(win))
            if amp >= RELEASED_DEG:
                released = True
            if released:
                quiet_s = quiet_s + dt if amp < STOP_DEG else 0.0
                if quiet_s >= STOP_QUIET_S:
                    print("decayed -- done.")
                    break
            if k % (5 * HZ) == 0:
                print(f"t={k * dt:6.1f}s  amplitude {amp:5.1f} deg{'' if released else '  (waiting for the release)'}")
                if k % (30 * HZ) == 0:
                    temps = {i: bus.read1(i, REG_TEMP) for i in IDS}
                    if max(temps.values()) > 60:
                        raise BusError(f"a servo is over 60 C: {temps}")
            if k * dt > MAX_S:
                print(f"{MAX_S:.0f} s limit -- stopping.")
                break
            k += 1
            time.sleep(max(0.0, t_next - time.perf_counter()))
    except KeyboardInterrupt:
        print("\nCtrl+C")
    except BusError as e:
        print("STOP:", e)
    finally:
        if logf:
            logf.close()
            print(f"log: {path}")
        print("relaxing all servos (the torso drops onto the cord stop)")
        bus.relax_all()
        bus.close()


if __name__ == "__main__":
    main()
