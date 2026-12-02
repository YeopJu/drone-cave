"""Dev: fly MODULE on SEED (target_error E); during home/land, record per tick which limit set the
speed: side-clearance cap (v_cap), tube braking (0.6*(r_ahead-0.6)), carrot proximity, or the
explicit v_max. Prints shares and mean values."""
import sys, importlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
M = importlib.import_module(mod)
A = M.Agent
rec = []
lim = []
orig = A.fly_to
def fly_to(self, p, pose, hits, obs, v_max=None):
    v = orig(self, p, pose, hits, obs, v_max)
    if self.mode in ("home", "land"):
        e = p - pose; rel = hits - pose
        dirn = e / (np.linalg.norm(e) + 1e-6)
        along = rel @ dirn; off = np.linalg.norm(rel - along[:, None] * dirn, axis=1)
        ahead = (along > 0) & (off < M.TUBE_R)
        r = along[ahead].min() if ahead.any() else 35.0
        if ahead.any():
            j = np.where(ahead)[0][np.argmin(along[ahead])]
            lim.append((self.mode, r, rel[j][2], dirn[2], np.linalg.norm(e), pose[2] - 0, obs.range_down, len(self.path), self.path_i))
        cap = v_max if v_max is not None else self.v_cap
        tube = 0.6 * (r - 0.6)
        prox = np.linalg.norm(e)
        rec.append((obs.t, self.mode, cap, tube, prox, np.hypot(v[0], v[1]), np.hypot(*obs.vel[:2]),
                    v_max is not None))
    return v
A.fly_to = fly_to
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero="default", imu="flight")
while sim.step():
    pass
s = sim.score(); print({k: s[k] for k in ("success", "lap_time_s", "rescued_at_s", "collisions", "worst_hit_ms")})
for mode in ("home", "land"):
    R = [r for r in rec if r[1] == mode]
    if not R:
        continue
    cap = np.array([r[2] for r in R]); tube = np.array([r[3] for r in R]); prox = np.array([r[4] for r in R])
    cmd = np.array([r[5] for r in R]); act = np.array([r[6] for r in R]); fixed = np.array([r[7] for r in R])
    lim_tube = tube < cap
    print(f"{mode}: ticks {len(R)} cmd {cmd.mean():.2f} actual {act.mean():.2f} cap {cap.mean():.2f} "
          f"tube-limited {lim_tube.mean()*100:.0f}% (mean tube speed there {np.clip(tube[lim_tube],0.3,None).mean() if lim_tube.any() else 0:.2f}) "
          f"carrot<1m {np.mean(prox < 1.0)*100:.0f}% fixed-vmax {fixed.mean()*100:.0f}% "
          f"cmd<1 {np.mean(cmd<1)*100:.0f}%")
    print("  cap pct 10/50/90", np.round(np.percentile(cap, [10, 50, 90]), 2),
          " tube pct 10/50/90", np.round(np.percentile(np.clip(tube, 0.3, 3), [10, 50, 90]), 2))
H = [x for x in lim if x[0] == "home" and 0.6 * (x[1] - 0.6) < 1.5]
if H:
    H = np.array([x[1:] for x in H], dtype=float)
    print("home tube-limited (<1.5 m/s) n", len(H))
    for name, col in (("r_ahead", 0), ("hit dz", 1), ("dir z", 2), ("carrot dist", 3), ("range_down", 5), ("path left", 6)):
        v = H[:, col] if col != 6 else H[:, 6] - H[:, 7]
        print(f"  {name:12s} pct 10/50/90 {np.round(np.percentile(v[np.isfinite(v)], [10, 50, 90]), 2)}")
    print("  hit below drone (dz<-0.5):", np.mean(H[:, 1] < -0.5).round(2), " above (dz>0.5):", np.mean(H[:, 1] > 0.5).round(2))
sim.close()
