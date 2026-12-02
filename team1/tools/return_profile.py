"""Dev check: fly MODULE on SEED (target_error E); per phase print time, path length, mean speed,
time spent slow, and the home-leg breakdown (crumb flight vs. landing)."""
import sys, importlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator

mod, seed, te = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
A = importlib.import_module(mod).Agent
cfg = SimConfig(target_error_m=te)
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=cfg, odom="default", lidar="lite", seed=seed,
                aero="default", imu="flight")
rows = []
while sim.step():
    ag = sim.agents[0] if hasattr(sim, "agents") else None
    mode = getattr(ag, "mode", "?") if ag is not None else "?"
    rows.append((sim.t, *sim.drones[0].true_pos(), mode, getattr(ag, "v_cap", 0.0)))
s = sim.score()
print(s)
t = np.array([r[0] for r in rows]); P = np.array([r[1:4] for r in rows]); M = [r[4] for r in rows]
vc = np.array([r[5] for r in rows])
sp = np.r_[0, np.linalg.norm(np.diff(P[:, :2], axis=0), axis=1) / np.diff(t)]
for m in dict.fromkeys(M):
    k = np.array([x == m for x in M])
    if k.sum() < 2:
        continue
    seg = np.linalg.norm(np.diff(P[k], axis=0), axis=1).sum()
    T = k.sum() * (t[1] - t[0])
    print(f"{m:8s} {T:7.1f}s  path {seg:7.1f} m  mean {seg / T:4.2f} m/s  "
          f"<1m/s {np.mean(sp[k] < 1.0) * 100:4.0f}%  v_cap mean {vc[k].mean():.2f}")
k = np.array([x == "home" for x in M])
if k.any():
    i0 = np.argmax(k); print("home starts at", t[i0], "from", np.round(P[i0], 1))
    # straight distance and speed histogram in home
    h = sp[k]
    print("home speed pct 10/50/90:", np.round(np.percentile(h, [10, 50, 90]), 2))
sim.close()
