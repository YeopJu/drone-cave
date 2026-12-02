"""Dev: fly MODULE on SEED until it turns for home; save its map, crumbs and pose to OUT.npz."""
import sys, importlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te, out = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), sys.argv[4]
A = importlib.import_module(mod).Agent
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero="default", imu="flight")
while sim.step():
    ag = sim.agents[0]
    if ag.mode == "home":
        break
m = ag.map
np.savez_compressed(out, L=m.L, origin=np.asarray(getattr(m, "origin", getattr(m, "lo", 0))), crumbs=np.array(ag.crumbs),
                    pose=ag.plan_pose, base=ag.base, t=sim.t, true=sim.drones[0].true_pos())
print("saved at t", sim.t, "crumbs", len(ag.crumbs))
sim.close()
