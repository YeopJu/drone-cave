"""Dev: fly MODULE on SEED/TE; every 5 s in search, print true pos, distance & height to the survivor,
range_down, goal, search flag, looked-cell count, target."""
import sys, importlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
A = importlib.import_module(mod).Agent
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero="default", imu="flight")
ag, d = sim.agents[0], sim.drones[0]
tgt = sim.target()
print("hint", np.round(ag.hint, 1), "survivor", np.round(tgt, 1))
nxt = 150
while sim.step():
    if sim.t >= nxt and ag.mode == "search":
        nxt += 5
        p = d.true_pos(); r = p - tgt
        print(f"t={sim.t:6.1f} true={np.round(p,1).tolist()} dxy={np.hypot(r[0],r[1]):5.1f} dz={r[2]:5.1f} "
              f"search={ag.search} looked={len(ag.looked)} goal={None if ag.goal is None else np.round(ag.goal,1).tolist()} "
              f"giveups={ag.target_giveups} bt={ag.backtrack is not None}", flush=True)
    if ag.mode != "search" and sim.t > nxt:
        break
print("rescued", sim.score()["rescued_at_s"])
sim.close()
