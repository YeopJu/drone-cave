"""Dev: fly MODULE on SEED/TE; from T0 print every 0.5 s the true pos, agent pose, GPS, distance of
truth and pose to base, mode, range_down, drone status; and every Command(land=True)."""
import sys, importlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te, t0 = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
M = importlib.import_module(mod); A = M.Agent
last = {}
orig = A.step
def step(self, obs):
    c = orig(self, obs)
    last["obs"], last["cmd"] = obs, c
    return c
A.step = step
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero=__import__("os").environ.get("AERO", "default"), imu="flight")
ag = sim.agents[0]; d = sim.drones[0]
base = np.array(sim.base, dtype=float)
print("agent base", np.round(ag.base, 2), "sim base", np.round(base, 2), "entrance", np.round(ag.entrance, 1))
nxt = t0
while sim.step():
    o, c = last.get("obs"), last.get("cmd")
    if sim.t >= nxt or (c is not None and c.land):
        nxt = sim.t + 0.5
        p = d.true_pos()
        pose = getattr(ag, "plan_pose", None)
        print(f"t={sim.t:6.1f} st={d.status} mode={ag.mode} true={np.round(p,2).tolist()} "
              f"truth-base={np.hypot(*(p-base)[:2]):.2f} gps={None if o.gps is None else np.round(o.gps,2).tolist()} "
              f"odom+corr={np.round(np.asarray(o.pos)+ag.corr,2).tolist()} rd={o.range_down:.2f} land={c.land if c else None}", flush=True)
print(sim.score()["success"], d.status)
sim.close()
