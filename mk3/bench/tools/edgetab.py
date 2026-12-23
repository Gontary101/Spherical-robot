"""The table of edgespeed.py: worst angle and all angles for every speed and height, and which angles stay below 540 N.   edgetab.py out.jsonl ..."""
import json,sys,numpy as np
R=[r for f in sys.argv[1:] for r in map(json.loads,open(f)) if r['up'] and r['n']==1]
print('m/s mm | runs | worst angle: median / 95 / worst | all angles 0 to 30: median / 95 / worst | above 540 738 820 % | good angles (worst below 540)')
for v in sorted({r['v'] for r in R},reverse=True):
    for h in sorted({r['h'] for r in R}):
        Q=[r for r in R if r['v']==v and r['h']==h]; Y=sorted({r['yaw'] for r in Q}); m={y:np.array([r['edge'] for r in Q if r['yaw']==y]) for y in Y}
        if not Q: continue
        y=max(m,key=lambda k:m[k].max()); e=np.array([r['edge'] for r in Q]); p=lambda x:'%4.0f/%4.0f/%4.0f'%(np.median(x),np.percentile(x,95),x.max())
        print('%.1f %2d | %3d | %2d deg %s | %s | %3.0f %3.0f %3.0f | %s'%(v,h,len(Q),y,p(m[y]),p(e),*(100*np.mean(e>l) for l in (540,738,820)),' '.join('%d'%k for k in Y if m[k].max()<540)))
