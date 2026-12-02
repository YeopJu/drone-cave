"""Dev: fly agents.team1_slam on SEED/TE under AERO; from T0 print every DT s: true pos & vel, the
command, v_cap, mode, the sim's clearance and floor gap, and every new hit."""
import sys, os, importlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te, t0, dt = sys.argv[1], int(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4]), float(sys.argv[5])
A = importlib.import_module(mod).Agent
last = {}
orig = A.step
def step(self, obs):
    c = orig(self, obs); last["c"] = c; last["o"] = obs; return c
A.step = step
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero=os.environ.get("AERO", "default"), imu="flight")
ag, d = sim.agents[0], sim.drones[0]
nxt, nh = t0, 0
while sim.step():
    if len(d.hits) != nh:
        nh = len(d.hits); print(f"   HIT #{nh} at t={sim.t:.1f}: {d.hits[-1]:.2f} m/s status={d.status}")
    if sim.t >= nxt:
        nxt += dt
        c, o = last["c"], last["o"]
        print(f"t={sim.t:6.1f} {d.status} mode={ag.mode} true={np.round(d.true_pos(),2).tolist()} v={np.round(d.true_vel(),2).tolist()} "
              f"cmd={None if c.vel is None else np.round(c.vel,2).tolist()} land={c.land} vcap={getattr(ag,'v_cap',0):.2f} "
              f"clear={d.clearance:.2f} floor={d.floor_gap:.2f} rd={o.range_down:.2f}", flush=True)
print(sim.score()["success"], d.status, d.crash_cause)
sim.close()
