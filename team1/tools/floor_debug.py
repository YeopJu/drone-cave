"""Dev check: fly the dev agent N s, then report how much of the planning box the floor rule removes."""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig  # noqa: E402
from cavesim.sim import Simulator  # noqa: E402
import agents.team1_slam_dev as dev  # noqa: E402
from scipy.ndimage import distance_transform_edt  # noqa: E402

seed, te, until = int(sys.argv[1]), float(sys.argv[2]), float(sys.argv[3])
sim = Simulator(Path("maps/rescue_easy"), 1, dev.Agent, cfg=SimConfig(target_error_m=te), odom="default",
                lidar="lite", seed=seed, aero="default", imu="flight")
while sim.t < until and sim.step():
    pass
a = sim.agents[0]
pose = a._pose
m = a.map
half = np.array([dev.PLAN_XY, dev.PLAN_XY, dev.PLAN_Z])
sl, lo = m.crop(pose, half)
L = m.L[sl]
occ = L >= dev.OCC
clear = distance_transform_edt(~occ) * dev.VOX
free = (L < 0) & (clear >= dev.CLEAR)
zs = sl[2].start
z0 = max(0, zs - int(round(dev.FLOOR_MAX / dev.VOX)))
col = m.L[sl[0], sl[1], z0:sl[2].stop] > 0
below = np.logical_or.accumulate(col, axis=2)
floor = below[:, :, zs - z0 - 1: zs - z0 - 1 + occ.shape[2]]
print("t", round(sim.t), "true", np.round(sim.drones[0].true_pos(), 1), "pose", np.round(pose, 1), "mode", a.mode)
print("grid shape", m.L.shape, "origin", m.origin, "crop", [(s.start, s.stop) for s in sl], "z0", z0)
print("free voxels", int(free.sum()), "free with floor", int((free & floor).sum()))
print("occupied voxels in crop", int(occ.sum()), "in column (incl. below)", int(col.sum()))
i = m.index(pose) - lo
print("drone voxel", i, "occ below drone column:", np.flatnonzero(col[i[0], i[1]])[:10] + z0, "drone z idx", i[2] + zs)
w = m.center(np.argwhere(free) + lo); fl = floor[free]
for name, sel in [("x>16 (cave side)", w[:, 0] > 16), ("x<16 (outside)", w[:, 0] <= 16)]:
    print(name, "free", int(sel.sum()), "with floor", int((sel & fl).sum()))
sim.close()
