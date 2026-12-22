"""prfjoin.py name: joins the jobs of prf.sh, one line per law and load, counted from the files themselves"""
import sys,glob,re,os; from collections import defaultdict; import numpy as np
os.chdir(os.path.dirname(os.path.abspath(__file__))); nm=sys.argv[1]; G=defaultdict(lambda:[[],[],[],set()])
LIM=[('body',lambda o:o[17]*1e3,0.),('tipwheel',lambda o:o[30],383.),('tip',lambda o:max(o[18],o[19]),515.),('side',lambda o:max(o[24],o[25]),80.),('edge',lambda o:o[39],600.),('tread',lambda o:o[41],1440.),('over',lambda o:max(o[60],o[35])*1e3,.15)]
for f in sorted(glob.glob('res/%s/*.txt'%nm)):
    b=os.path.basename(f)[:-4]; law,load,s0=b.rsplit('_',2); t=open(f).read(); L=[l for l in t.splitlines() if re.match(r'\d+ (VALID|ok|BAD)',l)]; g=G[law,load]; g[0]+=L; g[3]|=set(re.findall(r'\[on (\w+)\]',t))
    m=re.search(r'controller (\w+)',t); g[2].append((b,len(L),m and m.group(1)))
    n=f[:-4]+'.npy'
    if os.path.exists(n): g[1]+=list(np.load(n))
out=[]
for (law,load),(L,O,J,ms) in sorted(G.items()):
    W=[o for o in O if o[10]==0]; n=len(L); ok=sum(' BAD ' not in l for l in L); va=sum(' VALID ' in l for l in L); bad=defaultdict(int); over540=sum(540<o[39]<=600 for o in W)
    for o in W:
        for k,fn,l in LIM:
            if fn(o)>l+1e-6: bad[k]+=1
    for l in L:
        if ' BAD ' in l: bad[' '.join(l.split(' mu ')[1].split()[1:])]+=1
    out.append('%s load %s: %d climbs (%d rows), %d to the end, %d inside every limit (edge 600 N; 540 until 22 Dec: %d between) | not: %s | machines %s, controller %s'%(law,load,n,len(O),ok,va,over540,dict(bad),'+'.join(sorted(ms)),'/'.join(sorted({str(j[2]) for j in J}))))
    if W:
        A=np.array(W); q=lambda v:'%.0f/%.0f'%(np.median(v),v.max()); d=np.degrees
        out.append('    median/worst of the completed: edge %s N, tread %s, tip wheel %s, tip %s, along %s, across %s, sideways %s, overlap %.2f/%.2f mm, body %.1f, lean %.1f/%.1f, pitch %.0f..%.0f, rms %s N m, time %.1f/%.1f s, repeats %d'%(q(A[:,39]),q(A[:,41]),q(A[:,30]),q(A[:,18:20].max(1)),q(A[:,20:22].max(1)),q(A[:,22:24].max(1)),q(A[:,24:26].max(1)),np.median(np.maximum(A[:,60],A[:,35]))*1e3,np.maximum(A[:,60],A[:,35]).max()*1e3,A[:,17].max()*1e3,np.median(d(A[:,4])),d(A[:,4]).max(),d(A[:,3].min()),d(A[:,2].max()),q(A[:,5:9].max(1)),np.median(A[:,1]),A[:,1].max(),A[:,11].sum()))
    out+=['    '+l[:230] for l in L if ' VALID ' not in l]
open('res/%s.txt'%nm,'w').write('\n'.join(out)+'\n'); print('\n'.join(out))
