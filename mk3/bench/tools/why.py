import json,sys,os,collections; sys.path[:0]=['../..','../../sim']; from sim.model import EDGE_LIMIT; EL=EDGE_LIMIT[0]        # 540 N until 22 Dec 14 h UTC
d=sys.argv[1]; R=[json.load(open(os.path.join(d,f))) for f in sorted(os.listdir(d)) if f[-1]!='~']
C=collections.Counter(); ex=collections.defaultdict(list)
for r in R:
    w=[]
    t=r['tip'][3]; h=r['half']; p=r['pen_mm']; F=r['loads']
    if not r['ok']: w.append('not climbed')
    if t>.15: w.append('tip>.15')
    elif t>0 and (h is None or h>t): w.append('half rises')
    if p[2]>0: w.append('body')
    if p[0]>6 or r['pen_rest_mm']>3: w.append('tyre')
    for a,b,n in zip(F,(1440,515,383,80),('wheel','front','rear','side')):
        if a>b: w.append(n)
    if r['edge']>EL: w.append('edge')
    for x in w: C[x]+=1; ex[x].append((r['name'][5:],t,h,p[2],F,r['edge']))
    if not w: C['clean']+=1
print(len(R),dict(C))
for k in ex:
    if k!='half rises': print(k,*ex[k][:7],sep='\n   ')
hr=[(e[1],e[2]) for e in ex['half rises']]; print('half rises:',sorted(hr,key=lambda x:-(x[1] or 9))[:12])
print('worst tip excess', max(r['tip'][3] for r in R), 'landing >.3:', sum(r['tip'][4]>.3 for r in R), '>.5:', sum(r['tip'][4]>.5 for r in R), 'max', max(r['tip'][4] for r in R))
