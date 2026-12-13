import json, os, glob
def J(f):
    try:
        for l in open(f, encoding="utf-8", errors="ignore"):
            if l.startswith("{"): return json.loads(l)
    except FileNotFoundError: return None
def v75(b, s):
    return J(f"C:/work/{'sweep_v75' if s <= 30 else 'hold_v75'}/{b}.log")
seeds = sorted(os.path.basename(f)[:-4] for f in glob.glob("C:/work/quick_v77/*.log"))
tot = {}
print(f"{'run':14} {'v54 d':>6} {'v75 d':>6} | " + " | ".join(f"{n}: lap d  vs54 vs75 hit" for n in ("v77", "v78")))
for b in seeds:
    s = int(b.split("seed")[1]); a = J(f"C:/work/land_v54/{b}.log"); c = v75(b, s)
    row = f"{b:14} {a.get('land_dist', float('nan')) if a else float('nan'):6.2f} {c.get('land_dist', float('nan')):6.2f} |"
    for n in ("v77", "v78"):
        v = J(f"C:/work/quick_{n}/{b}.log")
        if v is None: row += " (none) |"; continue
        sh = v["rescued_at_s"].get("0", 0) - c["rescued_at_s"].get("0", 0)
        if not v["success"]: row += f" FAIL d {v.get('land_dist')} |"; tot.setdefault(n, []).append(None); continue
        d54 = v["lap_time_s"] - a["lap_time_s"] if a and a["success"] else float("nan"); d75 = v["lap_time_s"] - c["lap_time_s"]
        h = max(v["worst_hit_ms"] or [0])
        tot.setdefault(n, []).append((d54, d75, h, v["land_dist"], abs(sh) > 0.05))
        row += f" {v['lap_time_s']:6.1f} {v['land_dist']:4.2f} {d54:+5.1f} {d75:+5.1f} {h:.2f}{' SHIFT' if abs(sh)>0.05 else ''} |"
    print(row)
for n, L in tot.items():
    ok = [x for x in L if x]
    print(f"{n}: ok {len(ok)}/{len(L)} sum vs v54 {sum(x[0] for x in ok):+.1f} sum vs v75 {sum(x[1] for x in ok):+.1f} max hit {max(x[2] for x in ok):.2f} max land_dist {max(x[3] for x in ok):.2f} rescue moved {sum(x[4] for x in ok)}")
