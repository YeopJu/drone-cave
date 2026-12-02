"""Dev: fly MODULE on SEED (target_error E). Every tick, record the mode and which limit set the speed:
tube braking, side cap, explicit v_max, carrot near, vertical clip, or no fly_to at all (hold/backoff/
land command). Prints the time share and the time lost against V_FAST per limiter and per mode."""
import sys, importlib
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path.cwd()))
from cavesim.config import SimConfig
from cavesim.sim import Simulator
mod, seed, te = sys.argv[1], int(sys.argv[2]), float(sys.argv[3])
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
    tube = max(0.6 * (r - 0.6), 0.3)
    en = np.linalg.norm(e); exy = np.hypot(e[0], e[1])
    vertical = exy < 0.5 * abs(e[2])          # mostly a climb/descent
    if vertical: lim = "vertical"
    elif en < 1.0: lim = "carrot-near"
    elif tube < cap - 0.05: lim = "tube"
    elif v_max is not None: lim = "fixed-vmax"
    elif cap < M.V_FAST - 0.05: lim = "side-cap"
    else: lim = "full"
    cur["lim"] = lim
    return v
def step(self, obs):
    cur.clear()
    c = orig_step(self, obs)
    rows.append((obs.t, getattr(self, "mode", "?"), cur.get("lim", "no-fly"), np.hypot(*obs.vel[:2]), abs(obs.vel[2])))
    return c
A.fly_to, A.step = fly_to, step
rows = []
sim = Simulator(Path("maps/rescue_easy"), 1, A, cfg=SimConfig(target_error_m=te), odom="default", lidar="lite",
                seed=seed, aero="default", imu="flight")
while sim.step():
    pass
s = sim.score(); print({k: s[k] for k in ("success", "lap_time_s", "rescued_at_s", "collisions", "worst_hit_ms")})
dt = 0.1
modes = list(dict.fromkeys(r[1] for r in rows))
lims = ["full", "side-cap", "tube", "fixed-vmax", "carrot-near", "vertical", "no-fly"]
for m in modes:
    R = [r for r in rows if r[1] == m]
    T = len(R) * dt
    print(f"\n{m}: {T:.1f}s  mean speed {np.mean([r[3] for r in R]):.2f}")
    for L in lims:
        Q = [r for r in R if r[2] == L]
        if not Q: continue
        sp = np.array([q[3] for q in Q])
        lost = (len(Q) * dt) * (1 - sp.mean() / M.V_FAST)      # s lost vs flying the same ground at V_FAST
        print(f"   {L:12s} {len(Q)*dt:6.1f}s  speed {sp.mean():.2f}  lost~{lost:5.1f}s")
sim.close()
