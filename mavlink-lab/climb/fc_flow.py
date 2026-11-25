import sys; from sweep import run, cost
M="sf=6,cr=1,frame=24000,maxpkt=66,split=fixed"
cases=[("none",[]) ]+[(f"rs{hz}/hi{hi}/p{p}",["--rs-hz",str(hz),"--flow-hi",str(hi),"--rs-policy",str(p)]) for hz in (5,10) for hi in (1024,4096,16384) for p in (0,1)]
for name,ex in cases:
    out=[]
    for lv in (-85,-100,-104):
        d=run(["--cap","../captures/mp.bin","--mode",M,"--scen",f"static:{lv}","--intf","2:2000"]+ex)
        out.append(f"{lv}: c={cost(d):6.1f} att95={d['att_age_p95']:5.0f} hz={d['att_hz']:.1f} par={d['param_s']:5.1f} rer={d['param_rereq']:3d} drop={d['rel_drop_air']}")
    print(f"{name:16}", " | ".join(out))
