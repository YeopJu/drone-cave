"""Return-phase profile from measure CSVs: time by mode and limiter after rescue."""
import glob, json, sys, csv, collections
import numpy as np
D = sys.argv[1]
tot = collections.Counter(); land_t = []; homet = []; spd = collections.defaultdict(list); n = 0
for f in sorted(glob.glob(f"{D}/*.csv")):
    if "explore" in f: continue
    try: js = json.load(open(f[:-4] + ".json"))
    except Exception: continue
    resc = js.get("rescued_at_s", {}).get("0"); lap = js.get("lap_time_s")
    if not resc or not lap: continue
    rows = [r for r in csv.DictReader(open(f)) if float(r["t"]) >= resc]
    if not rows: continue
    n += 1
    dt = 0.2
    t_land = None
    for r in rows:
        key = (r["mode"], r["lim"]); tot[key] += dt
        v = np.hypot(float(r["vx"]), float(r["vy"])); spd[r["mode"]].append(v)
        if r["mode"] == "land" and t_land is None: t_land = float(r["t"])
    if t_land: land_t.append(lap - t_land); homet.append(t_land - resc)
print("runs", n, "home mean", np.mean(homet).round(1), "land-mode mean", np.mean(land_t).round(1), "land max", np.max(land_t).round(1))
for k, v in sorted(tot.items(), key=lambda x: -x[1])[:20]:
    print(f"  {k[0]:8} {k[1]:14} {v/n:6.1f} s/run")
for m, v in spd.items(): print(m, "mean speed", np.mean(v).round(2))
