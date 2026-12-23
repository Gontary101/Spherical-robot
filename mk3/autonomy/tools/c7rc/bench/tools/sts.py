"""bench street runs over settings: sts.py PROCS kind seeds v 'ENV=..;ENV=..' ...   prints one line per setting"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees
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
    return st,seed,v,D(np.abs(L['pitch']).max()),D(np.abs(L['roll']).max()),r['loads'],r['num']['v'],r['num']['over'],r['num']['lost'],r['pen_mm'],r['tip'][3],r['tip'][4],r['wheel'],r['num']['lim']
def wl(Q,q):
    w=B.worst([r[12] for r in Q]); o=[]
    for k in('edge','flat'): o+=[q([r[12][k][0] for r in Q]),w[k+'_n'][0]/w['km'],w[k][1],w[k+'_n'][1]/w['km']]
    return *o,'%d (%d) N at %.0f deg'%tuple(w['tilt'])
if __name__=='__main__':
    procs,kind,seeds,V=int(sys.argv[1]),sys.argv[2],list(eval(sys.argv[3])),[float(x) for x in sys.argv[4].split(',')]
    with mp.Pool(procs,maxtasksperchild=8) as P: R=P.map(job,[(st,kind,s,v) for st in sys.argv[5:] for v in V for s in seeds],chunksize=1)
    print(B.M.tread_name(),flush=True)
    for st in sys.argv[5:]:
        for v in V:
            Q=[r for r in R if r[0]==st and r[2]==v]; n=len(Q); q=lambda x: '%.1f/%.1f/%.1f'%(np.median(x),np.percentile(x,90),max(x))
            p,ro,F=[r[3] for r in Q],[r[4] for r in Q],np.array([r[5] for r in Q])
            print('%-20s v %.1f cruises at %.2f | pitch %s >8: %d | roll %s | edge N %s >600: %.0f per km (15 Hz: %d, %.0f) | flat %s >1440: %.0f per km (15 Hz: %d, %.0f) | leaning %s | tips %d %d side %d | over %d lost %d of %d | tip exc %.2f land %.2f body %.1f | worst pitch #%d edge #%d'%(st,v,np.mean([r[6] for r in Q]),q(p),sum(x>8 for x in p),q(ro),*wl(Q,q),*F[:,1:].max(0),sum(bool(r[7]) for r in Q),sum(bool(r[8]) for r in Q),n,max(r[10] for r in Q),max(r[11] for r in Q),max(r[9][2] for r in Q),Q[int(np.argmax(p))][1],Q[int(np.argmax([r[12]['edge'][0] for r in Q]))][1]),flush=True)
