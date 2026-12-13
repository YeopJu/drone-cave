"""Analysis only: log land-mode internals every 0.2 s. Usage: land_dbg.py MOD SEED TE"""
import importlib, sys, json
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
A = importlib.import_module(mod).Agent
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero="default", imu="flight")
nxt = 0.0
while sim.step():
    a, d = sim.agents[0], sim.drones[0]
    if a.mode == "land" and sim.t >= nxt:
        nxt = sim.t + 0.2
        tp = d.true_pos(); p = getattr(a, "_pose", None)
        off = np.mean(a.gps_off, axis=0) if len(a.gps_off) else np.zeros(2)
        print(f"t={sim.t:6.1f} true={np.round(tp,2).tolist()} pose={None if p is None else np.round(p,2).tolist()} "
              f"gpsoff={np.round(off,2).tolist()} n={len(a.gps_off)} held={a.over_base_since}", flush=True)
s = sim.score(); print(json.dumps({k: s[k] for k in ("success", "lap_time_s", "worst_hit_ms", "final_drift_m")}))
