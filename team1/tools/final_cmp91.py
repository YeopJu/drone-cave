import glob, json, os, sys
import numpy as np
def L(d, te, lo, hi):
    R = {}
    for f in glob.glob(f"{d}/{te}_seed*.log"):
        s = int(os.path.basename(f)[:-4].split("seed")[1])
        if lo <= s <= hi:
            for l in open(f, encoding="utf-8", errors="ignore"):
                if l.startswith("{"): R[s] = json.loads(l)
    return R
def S(n, R):
    ok = [v for v in R.values() if v["success"]]
    lap = np.array([v["lap_time_s"] for v in ok]); out = np.array([v["rescued_at_s"]["0"] for v in ok])
    print(f"  {n:4} ok {len(ok)}/{len(R)} med {np.median(lap):.1f} mean {lap.mean():.1f} max {lap.max():.1f} ret {(lap-out).mean():.1f} "
          f"worst {max(max(v['worst_hit_ms'] or [0]) for v in R.values()):.2f} minbat {min(v['battery_min'] for v in R.values()):.3f} "
          f"fails {[k for k,v in R.items() if not v['success']]}")
def C(A, B):
    d = sorted((B[k]["lap_time_s"]-A[k]["lap_time_s"], k) for k in B if k in A and B[k]["success"] and A[k]["success"])
    rs = [k for k in B if k in A and abs(B[k]["rescued_at_s"].get("0",0)-A[k]["rescued_at_s"].get("0",0))>0.05]
    same = [x for x,k in d if k not in rs]
    print(f"  v91-v54: n {len(d)} better {sum(x<-0.05 for x,_ in d)} worse {sum(x>0.05 for x,_ in d)} mean {np.mean([x for x,_ in d]):+.2f} "
          f"| rescue moved {len(rs)} {sorted(rs)} | same-rescue mean {np.mean(same) if same else 0:+.2f} | worst {[(round(x,1),k) for x,k in d[-3:]]} best {[(round(x,1),k) for x,k in d[:3]]}")
sets = [("62 te0", "sweep_v54", "sweep_v91", "te0", 0, 30), ("62 te20", "sweep_v54", "sweep_v91", "te20", 0, 30),
        ("hold te0 (ref v52=v54)", "holdout_v52", "hold_v91", "te0", 31, 80), ("hold te20", "hold_v54", "hold_v91", "te20", 31, 80),
        ("wind te0", "wind_v54", "wind_v69", "te0", 0, 30), ("wind te20", "wind_v54", "wind_v69", "te20", 0, 30)]
for name, a, b, te, lo, hi in sets:
    A, B = L(a, te, lo, hi), L(b, te, lo, hi)
    print(name); S("v54", A); S("v91", B); C(A, B)
for name, d, lo, hi in [("ALL162", None, 0, 0)]:
    pass
