"""Dev harness: run an agent headless and print its mode next to the true position every N s.
Usage (from the repo root): python trace_run.py agents.team1_slam [seed] [every_s]"""
import importlib
import json
import sys
import time
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig  # noqa: E402
from cavesim.sim import Simulator  # noqa: E402

mod = sys.argv[1]
seed = int(sys.argv[2]) if len(sys.argv) > 2 else 0
every = float(sys.argv[3]) if len(sys.argv) > 3 else 20.0
target_error = float(sys.argv[4]) if len(sys.argv) > 4 else 0.0
A = importlib.import_module(mod).Agent
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=target_error), odom="default", lidar="lite",
                seed=seed, aero="default", imu="flight")
w0 = time.time()
nxt = 0.0
bat_min = 1.0
while sim.step():
    bat_min = min(bat_min, sim.drones[0].battery)
    if sim.t >= nxt:
        nxt += every
        d, a = sim.drones[0], sim.agents[0]
        tp = d.true_pos()
        pose = getattr(a, "_pose", None)
        err = None if pose is None else np.round(np.linalg.norm(pose - tp), 2)
        dbg = a.debug()
        print(f"t={sim.t:5.0f} wall={time.time() - w0:5.0f}s true={np.round(tp, 1).tolist()} "
              f"pose_err={err} goal={dbg.get('goal')} {dbg.get('mode')}", flush=True)
s = sim.score()
print(json.dumps({k: s[k] for k in ("success", "lap_time_s", "rescued_at_s", "crashed", "crash_cause",
                                    "collisions", "worst_hit_ms", "out_of_course", "battery_dead",
                                    "final_drift_m", "time_s") if k in s} | {"land_dist": round(float(np.linalg.norm((sim.drones[0].true_pos() - sim.base)[:2])), 2)} | {"battery_end": round(float(sim.drones[0].battery), 3),
                                                                            "battery_min": round(float(bat_min), 3)}))
sim.close()
