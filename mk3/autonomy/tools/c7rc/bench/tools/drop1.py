"""ground lost under the right tyre: drop1.py PROCS n ['(30,40)' mm]   the edge runs along the path; standing: the tyre is in the air from one moment to the next;
driving: with the step in the map (map) or not (blind). fell: had to get up; up: stands in drive again
within 15 s, 1 s without a command there (from the fall on it knows the ground); over: leaned more than 25 deg; body: deepest overlap of anything but wheels and tips"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp; WD=B.WD
D=np.degrees
HS=eval(sys.argv[3]) if len(sys.argv)>3 else (10,20,25,30,40)
def job(a):
    h,v,seen,k=a; g=np.random.default_rng(9000+k); y0=g.uniform(-.03,.03); mu=g.uniform(.6,.9); T=WD.Terrain()
    if v: T=T.box(-3.0,0,3.0,1.5,h)                            # whole width up to x = 0, then the left half
    xml,f=T.box(4.0 if v else 0.0,1.5+y0,4.0 if v else 3.0,1.5,h).out(); top=lambda x,y: 0*(np.asarray(x)+np.asarray(y))+h
    r=B.M.Robot(B.M.build_xml(xml,mu=mu)); WD.place(r,top,-1.2-.6*v+g.uniform(0,.3) if v else 0.); ll=B.LL.LowLevel(); est,sen=B.E.Estimator(),B.M.Sensors(r,k); ro=[];vs=[];F=[];X=[];V=[];fell=0;up=-1.;body=0.;good=0;al=1-math.exp(-2*math.pi*15*B.DT); lp=np.zeros(4)
    for i in range(int((3.0+(1.8+.6*v)/max(v,.1) if v else 3.0)/B.DT)):
        s=est.update(sen.read(),ll.alpha); t=i*B.DT; r.apply(ll.step(s,v if t>.5 else 0,0,B.DT,f if seen else top,hold=not v)); r.step(); q=r.state()
        lp+=al*(np.array(r.loads())-lp); F.append(lp.copy()); X.append(B.wheels(r)[1:]); V.append(q['v']); ro.append(q['lean']); fell|=ll.mode=='getup'
        if v and not vs and q['pos'][0]>-.02: vs.append(q['v'])
        if fell or q['pos'][0]>5: break
    for i in range(int(15/B.DT) if fell else 0):
        s=est.update(sen.read(),ll.alpha); r.apply(ll.step(s,0,0,B.DT,f)); r.step(); q=r.state(); body=max(body,r.depth()[2])
        lp+=al*(np.array(r.loads())-lp); F.append(lp.copy()); X.append(B.wheels(r)[1:]); V.append(q['v']); ro.append(q['lean'])
        good=good+1 if ll.mode=='drive' and abs(q['lean'])<.3 else 0
        if good*B.DT>1: up=(i+1)*B.DT-1; break
    return h,v,seen,bool(fell),D(np.abs(ro).max()),vs[0] if vs else float('nan'),q['pos'][0],np.max(F,0),B.wheel(np.array(X),V,np.array(ro)),up,body*1e3
if __name__=='__main__':
    WD=B.WD; n=int(sys.argv[2]); J=[(h/1e3,v,s,k) for v,s in((0,0),(.5,0),(1.,0),(1.5,0),(.5,1),(1.,1),(1.5,1)) for h in HS for k in range(n)]
    with mp.Pool(int(sys.argv[1]),maxtasksperchild=8) as P: R=P.map(job,J,chunksize=1)
    print(B.M.tread_name(),flush=True)
    for v,s in((0,0),(.5,0),(1.,0),(1.5,0),(.5,1),(1.,1),(1.5,1)):
        for h in HS:
            Q=[r for r in R if r[:3]==(h/1e3,v,s)]; F=np.max([r[7] for r in Q],0); W=B.worst([r[8] for r in Q])
            print(os.environ.get('TREAD','best'),'%2d mm %s %s: fell %d (up again %d, after at most %.1f s, body %.1f mm), over 25 deg %d of %d, lean max %.0f (median %.0f), speed at the edge %.2f, went past it %d, tips %d %d side %d, wheel on an edge %d (%d) flat %d (%d) leaning %d (%d) at %.0f deg'%(h,'%.1f m/s'%v if v else 'standing','map' if s else 'blind' if v else '',sum(r[3] for r in Q),sum(r[9]>0 for r in Q),max(r[9] for r in Q),max(r[10] for r in Q),sum(r[4]>25 for r in Q),len(Q),max(r[4] for r in Q),np.median([r[4] for r in Q]),np.nanmedian([r[5] for r in Q]) if v else 0,sum(r[6]>.2 for r in Q),*F[1:],*W['edge'],*W['flat'],*W['tilt']),flush=True)
