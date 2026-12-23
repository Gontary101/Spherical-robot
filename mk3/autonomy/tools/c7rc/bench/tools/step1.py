"""one step across the path, both tyres at once, taken at a held speed: step1.py PROCS n [heights mm] [speeds]   e: largest load of a wheel on an edge, f: flat (in brackets below 15 Hz), N; tilt deg"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp; WD=B.WD
D=np.degrees
def job(a):
    h,up,v,k=a; g=np.random.default_rng(700+k); xml,f=WD.kerb(h,x0=0.0 if up else -6.0,depth=6.0,yaw=g.uniform(-.03,.03) if k else 0.)
    r=B.M.Robot(B.M.build_xml(xml,mu=.7)); WD.place(r,f,-1.3-.6*v,g.uniform(-.1,.1),0.); ll=B.LL.LowLevel(); est,sen=B.E.Estimator(),B.M.Sensors(r,k); F=[];X=[];V=[];vx=[];pi=[];al=1-math.exp(-2*math.pi*15*B.DT); lp=np.zeros(4); bd=0
    for i in range(int((.5+(2.3+.6*v)/v+.8)/B.DT)):
        s=est.update(sen.read(),ll.alpha); r.apply(ll.step(s,v if i*B.DT>.5 else 0,0,B.DT,f)); r.step(); q=r.state(); w=np.array(r.loads()); lp+=al*(w-lp)
        F.append(lp.copy()); X.append(B.wheels(r)[1:]); V.append(q['v']); pi.append(q['lean'])
        if abs(q['pos'][0])<.15: vx.append(q['v'])
        if q['pos'][0]>1.0: break
    return h,up,v,np.max(F[250:],0),B.wheel(np.array(X[250:]),V[250:],np.array(pi[250:])),np.mean(vx) if vx else 0.,D(np.abs(pi).max()),ll.mode
if __name__=='__main__':
    n=int(sys.argv[2]); H=eval(sys.argv[3]) if len(sys.argv)>3 else (5,10,15,20,25,30); V=eval(sys.argv[4]) if len(sys.argv)>4 else (.4,.6,.8,1.,1.25,1.5)
    with mp.Pool(int(sys.argv[1]),maxtasksperchild=8) as P: R=P.map(job,[(h/1e3,u,v,k) for u in(0,1) for h in H for v in V for k in range(n)],chunksize=1)
    print(B.M.tread_name(),flush=True)
    for u in(0,1):
        for h in H:
            o=[]
            for v in V:
                Q=[r for r in R if r[:3]==(h/1e3,u,v)]; o.append('%.2f: e %d (%d) f %d (%d) tip %d %.0f°%s'%(np.mean([r[5] for r in Q]),*B.worst([r[4] for r in Q])['edge'],*B.worst([r[4] for r in Q])['flat'],max(r[3][1:3].max() for r in Q),max(r[6] for r in Q),'!' if any(r[7]!='drive' for r in Q) else ''))
            print('%s %2d mm |'%('up  ' if u else 'down',h),' | '.join(o),flush=True)
