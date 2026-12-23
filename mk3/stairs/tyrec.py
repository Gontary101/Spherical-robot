"""tyrec.py folder|files [limit mm]: what the tyres went through at the nosings, from recordings of ev.py (TYREC=folder): every contact of a wheel with an edge = one episode"""
import sys,glob,os,numpy as np
a=sys.argv[1]; F=sorted(glob.glob(a+'/*.npz')) if os.path.isdir(a) else [a]; LIM=[float(x) for x in sys.argv[2:]] or [6.,7.,8.]
E=[]
for i,fn in enumerate(F):
    z=np.load(fn); q=z['tyr']
    for w in (0,1):
        d,f=q[:,1+w]*1e3,q[:,3+w]; on=d>.05; t=q[:,0]
        if not on.any(): continue
        j=np.where(on)[0]; br=np.where((np.diff(j)>1)|(np.diff(t[j])>.003))[0]+1
        for g in np.split(j,br): m=g[d[g].argmax()]; dt=np.median(np.diff(t)) ; E.append([i,bool(z['ok']),w,q[m,6],t[m],q[m,5],d[m],f[m],f[g].max(),(t[g[-1]]-t[g[0]]+dt)*1e3]+[(d[g]>l).sum()*dt*1e3 for l in LIM])
E=np.array(E,float); ok=E[E[:,1]==1]; n=len(set(ok[:,0]))
print('%d recordings, %d completed; contacts of one wheel with an edge in completed climbs: %d'%(len(F),n,len(ok)))
print('deepest per climb (mm): median %.1f, 90%% %.1f, worst %.1f'%tuple(np.quantile([ok[ok[:,0]==i,6].max() for i in set(ok[:,0])],(.5,.9,1.))))
for k,l in enumerate(LIM):
    q=ok[ok[:,6]>l]; print('above %.1f mm: %.1f times per climb and wheel pair, in %d of %d climbs; one stay: median %.0f ms, longest %.0f ms; load at the deepest point median %.0f N, largest %.0f N'%(l,len(q)/max(n,1),len(set(q[:,0])),n,np.median(q[:,10+k]) if len(q) else 0,q[:,10+k].max() if len(q) else 0,np.median(q[:,7]) if len(q) else 0,q[:,8].max() if len(q) else 0))
b=ok[ok[:,6].argmax()]; print('worst: %s, wheel %s, edge %d at %.2f s, contact %.0f deg from straight below, %.1f mm, %.0f N, contact lasted %.0f ms'%(os.path.basename(F[int(b[0])]),'LR'[int(b[2])],b[3],b[4],b[5],b[6],b[7],b[9]))
