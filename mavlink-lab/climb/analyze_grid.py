import json, sys, collections
rows=[json.loads(l) for l in open(sys.argv[1])]
by=collections.defaultdict(dict)
for d in rows:
    m,lv=d['label'].rsplit('|',1); by[int(lv)][m]=d
for lv in sorted(by, reverse=True):
    best=sorted(by[lv].items(), key=lambda kv: kv[1]['cost'])[:int(sys.argv[2]) if len(sys.argv)>2 else 4]
    print(f"== {lv} dBm up / {lv-6} down: {len(by[lv])} modes")
    for m,d in best:
        print(f"  {d['cost']:6.1f} {m:50} att95={d['att_age_p95']:5.0f} hz={d['att_hz']:.1f} rtt95={d['rtt_p95']:4.0f} par={d['param_s']:5.1f} mis={d['mission_s']:5.1f}")
