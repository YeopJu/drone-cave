import glob, json, os
import numpy as np
def L(dirs):
    R = {}
    for d in dirs:
        for f in glob.glob(f"C:/work/{d}/*.log"):
            for l in open(f, encoding="utf-8", errors="ignore"):
                if l.startswith("{"): R[os.path.basename(f)[:-4]] = json.loads(l)
    return R
a, b = L(["land_v54"]), L(["sweep_v75", "hold_v75"])
k = sorted(set(a) & set(b))
for n, R in (("v54", a), ("v75", b)):
    d = np.array([R[x]["land_dist"] for x in k if "land_dist" in R[x]])
    ok = sum(R[x]["success"] for x in k)
    print(f"{n}: n {len(d)} ok {ok} mean {d.mean():.2f} p90 {np.percentile(d,90):.2f} max {d.max():.2f} >1.5 {sum(d>1.5)} >1.8 {sum(d>1.8)} >2.0 {sum(d>2.0)} >2.5 {sum(d>2.5)}")
    print("   top:", sorted(((round(R[x]['land_dist'],2), x) for x in k), reverse=True)[:8])
print("v54 rerun lap mismatch vs original:", [x for x in k if a[x]["success"] and abs(a[x]["lap_time_s"] - (json.loads([l for l in open(f"C:/work/{'sweep_v54' if int(x.split('seed')[1])<=30 else ('hold_v54' if x.startswith('te20') else 'holdout_v52')}/{x}.log", encoding='utf-8', errors='ignore') if l.startswith('{')][0])['lap_time_s'] or 0)) > 0.05][:10])
