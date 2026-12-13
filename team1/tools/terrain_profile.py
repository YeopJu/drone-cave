"""Dev analysis: fly MODULE on SEED (te 0); every 0.5 s record true position, horizontal/vertical speed,
side clearance (LiDAR, rock within +-0.8 m of the drone's height), floor (range_down) and ceiling (ray up)
distance, mode and the speed limit in force; then cut the flown route into 20 m sections and print, per
section, length, height change, slope, time, mean speed, what limited it. Output: CSV + summary."""
import sys, importlib, csv
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, out = sys.argv[1], int(sys.argv[2]), sys.argv[3]
M = importlib.import_module(mod); A = M.Agent
cur = {}
orig_fly, orig_step = A.fly_to, A.step
def fly_to(self, p, pose, hits, obs, v_max=None):
    v = orig_fly(self, p, pose, hits, obs, v_max)
    e = p - pose; rel = hits - pose
    dirn = e / (np.linalg.norm(e) + 1e-6)
    along = rel @ dirn; off = np.linalg.norm(rel - along[:, None] * dirn, axis=1)
    ahead = (along > 0) & (off < M.TUBE_R)
    r = along[ahead].min() if ahead.any() else 35.0
    cap = v_max if v_max is not None else self.v_cap
    tube = max(M.TUBE_GAIN * (r - 0.6), 0.3)
    exy = np.hypot(e[0], e[1])
    if exy < 0.5 * abs(e[2]): lim = "vertical"
    elif tube < cap - 0.05: lim = "tube"
    elif v_max is not None: lim = "fixed"
    elif cap < M.V_FAST - 0.05: lim = "side"
    else: lim = "full"
    side = np.abs(rel[:, 2]) < M.CLEAR_BAND
    cur.update(lim=lim, side=float(np.hypot(rel[side, 0], rel[side, 1]).min()) if side.any() else 35.0)
    return v
def step(self, obs):
    cur.clear()
    c = orig_step(self, obs); cur["mode"] = self.mode
    return c
A.fly_to, A.step = fly_to, step
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(), odom="default", lidar="lite", seed=seed,
                aero="default", imu="flight")
d = sim.drones[0]; rows = []; nxt = 0.0; o_last = None
while sim.step():
    if sim.t >= nxt:
        nxt += 0.5
        p = d.true_pos(); v = d.true_vel()
        r = sim.pb.rayTest(p.tolist(), (p + [0, 0, 30]).tolist())[0]
        ceil = r[2] * 30 if r[0] >= 0 else np.inf
        rd = sim.agents[0]._range_down
        rows.append([round(sim.t, 1), cur.get("mode", "?"), *np.round(p, 2), round(float(np.hypot(v[0], v[1])), 2),
                     round(float(v[2]), 2), round(cur.get("side", np.nan), 2), round(float(rd), 2) if rd is not None else "",
                     round(float(ceil), 2), cur.get("lim", "nofly")])
s = sim.score(); print({k: s[k] for k in ("success", "lap_time_s", "rescued_at_s")})
with open(out, "w", newline="") as f:
    w = csv.writer(f); w.writerow(["t", "mode", "x", "y", "z", "v_xy", "v_z", "side_clear", "floor", "ceiling", "limit"]); w.writerows(rows)
sim.close()
