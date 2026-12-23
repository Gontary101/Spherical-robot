"""tilt against speed on a street: slab.py PROCS LIMITER(0/1) kind seeds v...   one line per speed, roll/pitch per seed"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees
def job(a):
    v,s,kind,off,noise=a
    if off:
        import ride; ride.Ride.limit=lambda self:9.0
    L=B.run([(1.0,0,0),(8.0/v+.8,v,0)],B.WD.street(kind,s,half=(12.0,4.0)),x=-6.0,seed=s,mu=.7,on=True,noise=noise)
    i=int(1.6/B.DT); r,p=D(L['roll'][i:]),D(L['pitch'][i:]); f=np.fft.rfftfreq(len(r),B.DT)
    pk=lambda x: f[(np.abs(np.fft.rfft(x-x.mean()))*(f>.5)).argmax()]
    n=L.a[:,B.C['fw']]
    return v,np.abs(r).max(),r.std(),pk(r),np.abs(p-np.median(p)).max(),p.std(),pk(p),L.loads()[0],max(L.loads()[1:3]),L['v'][i:].mean(),(L['z'][i:].max()-L['z'][i:].min())*1e3
if __name__=='__main__':
    procs=int(sys.argv[1]); off=sys.argv[2]=='0'; kind=sys.argv[3]; seeds=list(eval(sys.argv[4])); V=[float(x) for x in sys.argv[5:]]; noise=os.environ.get('NOISE','1')=='1'
    with mp.Pool(procs) as P: R=P.map(job,[(v,s,kind,off,noise) for v in V for s in seeds],chunksize=1)
    for v in V:
        Q=np.array([r[1:] for r in R if r[0]==v]); m=np.median(Q,0); x=Q.max(0)
        print('v %.1f got %.2f | roll max med %4.1f worst %4.1f, std %.1f, peak %.1f Hz | pitch max med %4.1f worst %4.1f, std %.1f, peak %.1f Hz | wheel med %4.0f worst %4.0f tip %4.0f | over 25: %d of %d'%(v,m[8],m[0],x[0],m[1],m[2],m[3],x[3],m[4],m[5],m[6],x[6],x[7],(Q[:,0]>25).sum()+(Q[:,3]>25).sum(),len(Q)),flush=True)
