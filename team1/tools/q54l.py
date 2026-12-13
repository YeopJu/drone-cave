"""Quick compare vs v54 (land_v54 reference, has land_dist). Usage: q54l.py DIR..."""
import glob, json, os, sys
def J(f):
    try:
        for l in open(f, encoding="utf-8", errors="ignore"):
            if l.startswith("{"): return json.loads(l)
    except FileNotFoundError: return None
for D in sys.argv[1:]:
    print("==", D); S = 0; n = 0; mv = []; hit = 0; md = 0; fails = []; bat = 1; L = []
    for f in sorted(glob.glob(f"C:/work/{D}/*.log")):
        v = J(f); b = os.path.basename(f)[:-4]; a = J(f"C:/work/land_v54/{b}.log")
        if v is None or a is None: continue
        sh = v["rescued_at_s"].get("0", 0) - a["rescued_at_s"].get("0", 0)
        if abs(sh) > 0.05: mv.append(b)
        h = max(v["worst_hit_ms"] or [0]); hit = max(hit, h); bat = min(bat, v["battery_min"])
        if not v["success"]: fails.append(b); print(f"  {b:14} FAIL dist {v.get('land_dist')}"); continue
        d = v["lap_time_s"] - a["lap_time_s"]; S += d; n += 1; md = max(md, v["land_dist"]); L.append(d)
        print(f"  {b:14} lap {v['lap_time_s']:6.1f} d {d:+5.1f} resc {sh:+.1f} hit {h:.2f} dist {v['land_dist']:.2f} (v54 {a['land_dist']:.2f})")
    print(f"  SUM n={n} fails={fails} rescue moved {len(mv)} {mv} | lap vs v54 sum {S:+.1f} mean {S/max(n,1):+.2f} better {sum(x<-0.05 for x in L)} worse {sum(x>0.05 for x in L)} | max hit {hit:.2f} | max dist {md:.2f} | min bat {bat:.3f}")
