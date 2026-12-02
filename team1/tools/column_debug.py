"""Dev check: fly the dev agent to time T, then print the map column (log-odds) under/over the drone."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig  # noqa: E402
from cavesim.sim import Simulator  # noqa: E402
import agents.team1_slam_dev as dev  # noqa: E402

seed, te, until = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
sim = Simulator(Path("maps/rescue_easy"), 1, dev.Agent, cfg=SimConfig(target_error_m=te), odom="default",
                lidar="lite", seed=seed, aero="default", imu="flight")
while sim.t < until and sim.step():
    pass
a, m = sim.agents[0], sim.agents[0].map
pose = a._pose
print("t", round(sim.t, 1), "true", np.round(sim.drones[0].true_pos(), 2), "pose", np.round(pose, 2))
i = m.index(pose)
col = m.L[i[0], i[1], :]
zs = m.center(np.array([[i[0], i[1], k] for k in range(len(col))]))[:, 2]
for k in range(max(0, i[2] - 70), min(len(col), i[2] + 30)):
    if col[k] != 0:
        print(f"  z={zs[k]:6.2f}  L={col[k]:3d}  {'<- drone' if k == i[2] else ''}")
# the simulator's own test at the true position
p = sim.drones[0].true_pos()
import cavesim.sim as S  # noqa: E402
ups = sim.pb.rayTestBatch([p.tolist()] * 2, [(p + [0, 0, 30]).tolist(), (p - [0, 0, 30]).tolist()],
                          collisionFilterMask=S.CAVE_GROUP)
print("sim ray up hit", ups[0][0] in sim.caves, "frac", round(ups[0][2], 3), "| down hit", ups[1][0] in sim.caves, "frac", round(ups[1][2], 3))
sim.close()
