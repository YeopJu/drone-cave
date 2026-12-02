"""Dev check: fly MODULE on SEED for T s; print mean horizontal speed and how far toward the survivor it got."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig  # noqa: E402
from cavesim.sim import Simulator  # noqa: E402
import importlib  # noqa: E402

mod, seed, until = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
A = importlib.import_module(mod).Agent
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(), odom="default", lidar="lite", seed=seed,
                aero="default", imu="flight")
sp, last = [], None
while sim.t < until and sim.step():
    p = sim.drones[0].true_pos()
    if last is not None:
        sp.append(np.linalg.norm((p - last)[:2]) * 10)
    last = p.copy()
s = sim.score()
goal = sim.target()
print(f"{mod.split('.')[-1]} seed {seed}: mean {np.mean(sp):.2f} m/s, left to survivor {np.linalg.norm(p - goal):.0f} m, "
      f"rescued {s['rescued_at_s']}, hits {s['collisions'][0]}", flush=True)
sim.close()
