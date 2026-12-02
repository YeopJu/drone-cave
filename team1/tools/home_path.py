import sys; import numpy as np
from scipy.ndimage import distance_transform_edt
from skimage.graph import MCP_Geometric
sys.path.insert(0, "C:/work/cave-drone-sim")
import agents.team1_slam as S
d = np.load(sys.argv[1]); L = d["L"]; origin = d["origin"]; VOX = S.VOX
idx = lambda p: np.floor(np.asarray(p) / VOX).astype(int) - origin
cen = lambda i: (np.asarray(i) + origin + 0.5) * VOX
cr = d["crumbs"]; pose = d["pose"]
print("map", L.shape, "crumbs", len(cr), "chain length", np.linalg.norm(np.diff(np.vstack([pose, cr[::-1]]), axis=0), axis=1).sum().round(1))
occ = L >= S.OCC
clear = distance_transform_edt(~occ) * VOX
trav = (L < 0) & (clear >= S.CLEAR)
above = np.zeros_like(occ); below = np.zeros_like(occ)
for k in range(1, int(round(S.CEIL_SOFT / VOX)) + 1): above[:, :, :-k] |= occ[:, :, k:]
for k in range(1, int(round(S.FLOOR_SOFT / VOX)) + 1): below[:, :, k:] |= occ[:, :, :-k]
cost = np.where(trav, 1.0 + S.WALL_W * np.clip(1.5 - clear, 0, None) + S.CEIL_W * above + S.FLOOR_W * below, -1.0)
a, b = tuple(idx(pose)), tuple(idx(cr[0]))
cost[a] = cost[b] = 1.0
m = MCP_Geometric(cost, fully_connected=True); cum, _ = m.find_costs([a], [b])
print("cum to base", cum[b] * VOX)
p = np.array([cen(q) for q in m.traceback(b)])
print("shortest path length", np.linalg.norm(np.diff(p, axis=0), axis=1).sum().round(1), "voxels", len(p))
# pure-length shortest (cost 1 on trav)
m2 = MCP_Geometric(np.where(trav | (np.indices(L.shape)[0] < -1), 1.0, -1.0), fully_connected=True)
c2 = np.where(trav, 1.0, -1.0); c2[a] = c2[b] = 1.0
m2 = MCP_Geometric(c2, fully_connected=True); m2.find_costs([a], [b])
p2 = np.array([cen(q) for q in m2.traceback(b)])
print("pure-length path", np.linalg.norm(np.diff(p2, axis=0), axis=1).sum().round(1))
print("straight", np.linalg.norm(pose - cr[0]).round(1))
