"""bench street runs over settings: sts.py PROCS kind seeds v 'ENV=..;ENV=..' ...   prints one line per setting"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees
def over838(L):
    """how often a main wheel's load (15 Hz) rises above 838 N, and the way driven (km)"""
    y=0.; n=0; a=1-math.exp(-2*math.pi*15*B.DT); up=False
    for x in L['fw']:
        y+=a*(x-y); n+=y>838 and not up; up=y>838 if not up else y>700
    return n,float(np.abs(L['v']).sum()*B.DT)/1e3
def job(a):
    st,kind,seed,v=a
    import ride
    for kv in filter(None,st.split(';')):
        k,x=kv.split('='); x=[float(y) for y in x.split(',')]
        setattr(B.LL.LowLevel if hasattr(B.LL.LowLevel,k) else B.LL.W.Drive if hasattr(B.LL.W.Drive,k) else ride.Ride if hasattr(ride.Ride,k) else B.LL.W.Params,k,x[0])
    H=[]; o=B.Log.__init__
    def init(self,rows,r,ll): o(self,rows,r,ll); H.append(self)
    B.Log.__init__=init
    r=B.street('street','x',seed,kind,v,**({'noise':True} if os.environ.get('NOISE')=='1' else {})); B.Log.__init__=o; L=H[0]
    return st,seed,v,D(np.abs(L['pitch']).max()),D(np.abs(L['roll']).max()),r['loads'],float(r['value'].split()[0]),r['num']['over'],r['num']['lost'],r['pen_mm'],r['tip'][3],r['tip'][4],over838(L)
if __name__=='__main__':
    procs,kind,seeds,V=int(sys.argv[1]),sys.argv[2],list(eval(sys.argv[3])),[float(x) for x in sys.argv[4].split(',')]
    with mp.Pool(procs,maxtasksperchild=8) as P: R=P.map(job,[(st,kind,s,v) for st in sys.argv[5:] for v in V for s in seeds],chunksize=1)
    print(B.M.tread_name(),flush=True)
    for st in sys.argv[5:]:
        for v in V:
            Q=[r for r in R if r[0]==st and r[2]==v]; n=len(Q); q=lambda x: '%.1f/%.1f/%.1f'%(np.median(x),np.percentile(x,90),max(x))
            p,ro,F=[r[3] for r in Q],[r[4] for r in Q],np.array([r[5] for r in Q])
            print('%-20s v %.1f cruises at %.2f | pitch %s >8: %d | roll %s | wheel %s >838: %d >1148: %d | tips %d %d side %d | over %d lost %d of %d | tip exc %.2f land %.2f body %.1f | worst pitch #%d load #%d | over 838 N: %.0f per km'%(st,v,np.mean([r[6] for r in Q]),q(p),sum(x>8 for x in p),q(ro),q(F[:,0]),(F[:,0]>838).sum(),(F[:,0]>1148).sum(),*F[:,1:].max(0),sum(bool(r[7]) for r in Q),sum(bool(r[8]) for r in Q),n,max(r[10] for r in Q),max(r[11] for r in Q),max(r[9][2] for r in Q),Q[int(np.argmax(p))][1],Q[int(np.argmax(F[:,0]))][1],sum(r[12][0] for r in Q)/sum(r[12][1] for r in Q)),flush=True)
