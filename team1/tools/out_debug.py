"""Dev: fly MODULE on SEED/TE; from T0 print every second the true pos, rock distance straight up/down
(the sim's out-of-course test), the agent's mode, goal, hint and target, and range_down."""
import sys, importlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te, t0 = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
A = importlib.import_module(mod).Agent
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero="default", imu="flight")
ag = sim.agents[0]
print("hint", np.round(ag.hint, 1), "true target", np.round(sim.target(), 1))
nxt = t0
while sim.step():
    if sim.t >= nxt:
        nxt += 1.0
        p = sim.drones[0].true_pos()
        r = sim.pb.rayTestBatch([p.tolist()] * 2, [(p + [0, 0, 30]).tolist(), (p - [0, 0, 30]).tolist()])
        up = r[0][2] * 30 if r[0][0] >= 0 else None
        dn = r[1][2] * 30 if r[1][0] >= 0 else None
        g = None if ag.goal is None else np.round(ag.goal, 1).tolist()
        print(f"t={sim.t:6.1f} true={np.round(p,1).tolist()} up={up and round(up,1)} down={dn and round(dn,1)} "
              f"mode={ag.mode} search={ag.search} goal={g} target={np.round(ag.target,1).tolist()} "
              f"bt={ag.backtrack is not None} out_s={sim.drones[0].out_s:.1f}", flush=True)
print(sim.score()["out_of_course"])
sim.close()
