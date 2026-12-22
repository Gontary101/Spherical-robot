"""rt1.py up-table back-table seed angle t0 t1 dt: trace of one climb given up on purpose"""
import sys,os; D=os.path.dirname(os.path.dirname(os.path.abspath(__file__)))+'/'; sys.path.insert(0,sys.path[0]+'/..')
import roll; from roll import *
P=np.load(sys.argv[1]); b=np.load(sys.argv[2]); roll.BACK=np.hstack([b,np.repeat(SEEDB[None,b.shape[1]:],len(b),0)]); sd=int(sys.argv[3]); A=float(sys.argv[4])
for q in ([sd] if sd>0 else range(-sd,-sd+9)):
    rng=np.random.default_rng(q); f=Flight(.1286,.32,n=5,jitter=.005,seed=q); f.sample(rng,1.); i=int(rng.integers(2,6)); f.at(i,dx=-.03,phi=.1); f.nb[8],f.nb[9]=i,math.radians(A)
    if sd<0: o,_=f.run(P,T=20.,i0=i,tmax=18.); print(q,i,WHY[int(o[10])],o[10],'t',o[1],'mu',f.info['mu'] if hasattr(f,'info') else ''); continue
    o,R=f.run(P,T=20.,i0=i,tmax=18.,rec=9000); print(q,i,WHY[int(o[10])],f.par); last=-9; t0,t1,dt=[float(z) for z in sys.argv[5:8]]
    for q in R:
        if q[18]>t1: break
        if q[18]<t0 or q[18]-last<dt-1e-6: continue
        last=q[18]; i=int(q[24]); X=f.Xr[min(i,f.n)]; h=f.Hr[max(i-1,0)]; ph=q[6]; aF,aR=C.STOW-q[12]+ph,C.STOW-q[13]-ph; c,s=math.cos(ph),math.sin(ph)
        print('%6.2f %s%d %d%d x %4.0f h %4.0f v %+.2f vz %+.2f a %3.0f pitch %3.0f om %+.1f lean %+.1f| tipF %4.0f %4.0f tipR %5.0f %4.0f | T %4.0f slip %+.2f F %4.0f R %4.0f | NF %4.0f NR %4.0f wheel %4.0f'%(q[18],('p','C')[int(q[23])],i,q[25],q[26],(q[0]-X)*1e3,(q[2]-h)*1e3,q[3],q[5],math.degrees(q[37]) if 0 else math.degrees(q[23+14]) ,math.degrees(ph),q[7],math.degrees(q[8]),(q[0]-X+C.PX*c+C.L*math.cos(aF))*1e3,(q[2]-h+C.PX*s+C.L*math.sin(aF)-C.TR)*1e3,(q[0]-X-C.PX*c-C.L*math.cos(aR))*1e3,(q[2]-h-C.PX*s+C.L*math.sin(aR)-C.TR)*1e3,q[19]+q[20],.29*(q[16]+q[17])/2-.29*q[7]-math.hypot(q[3],q[5]),q[21],q[22],q[41],q[42],q[43]))

