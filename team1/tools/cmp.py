import json,re,sys,statistics as st
def res(ds,e,s):
    for d in ds:
        try: t=open(f"{d}/te{e}_seed{s}.log",encoding="utf-8",errors="ignore").read()
        except: continue
        m=re.findall(r'\{"success".*\}',t)
        if m: return json.loads(m[-1])
    return None
A=sys.argv[1].split(","); B=sys.argv[2].split(",")
fail=0
for e in (0,20):
    a=[];b=[]
    for s in range(10):
        x=res(A,e,s); y=res(B,e,s)
        if y is None or not y["success"]: fail+=1
        print(f"te{e} s{s}: old {x and x['lap_time_s']}  new {y and (y['success'], y['lap_time_s'], y['collisions'], y['worst_hit_ms'], y['out_of_course'], y['crashed'])}")
        a.append(x["lap_time_s"]); 
        if y and y["success"]: b.append(y["lap_time_s"])
    print(f"te{e} median old {st.median(a):.1f} new {st.median(b) if b else None} mean old {st.mean(a):.1f} new {st.mean(b) if b else 0:.1f} ok {len(b)}/10")
print("FAILS", fail)
