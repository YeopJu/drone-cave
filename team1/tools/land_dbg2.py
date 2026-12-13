"""Analysis only: wrap Agent.step in land mode; log true pos, agent pose, gps offset, command. Usage: MOD SEED TE"""
import importlib, sys, json
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
A = importlib.import_module(mod).Agent
orig = A.step
REC = {}
def step(self, obs):
    c = orig(self, obs)
    if self.mode == "land":
        REC["v"] = None if c.vel is None else np.round(np.asarray(c.vel), 2).tolist()
        REC["land"] = bool(getattr(c, "land", False))
        REC["pose"] = np.round(np.asarray(obs.pos) + self.corr, 2).tolist()
        REC["off"] = np.round(np.mean(self.gps_off, axis=0), 2).tolist() if self.gps_off else None
        REC["rd"] = round(float(obs.range_down), 2) if np.isfinite(obs.range_down) else None
        REC["held"] = self.over_base_since
    return c
A.step = step
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero="default", imu="flight")
nxt = 0
while sim.step():
    if sim.agents[0].mode == "land" and sim.t >= nxt and REC:
        nxt = sim.t + 0.2
        print(f"t={sim.t:6.1f} true={np.round(sim.drones[0].true_pos(),2).tolist()} {REC}", flush=True)
s = sim.score(); print(json.dumps({k: s[k] for k in ("success", "lap_time_s")}))
