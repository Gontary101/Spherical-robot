"""on a slope: told to fold (deg, heading), then on flat ground as a ball onto a ramp: slopefold.py"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
def go(name,w,prog,yaw,standing,x=0.):
    xml,h=w; r=B.M.Robot(B.M.build_xml(xml,mu=.9)); B.WD.place(r,h,x,0,math.radians(yaw),standing=standing); ll=B.LL.LowLevel(); q=r.state(); x0=q['pos'][:2].copy(); seq=[]; vm=0; bl=set()
    if not standing: ll.want='fold'
    for T,v,rq in prog:
        for i in range(int(T/B.DT)):
            q=r.state(); r.apply(ll.step(q,v,0,B.DT,h,request=rq if i==0 else None)); r.step(); vm=max(vm,abs(q['v'])); bl.add(ll.blocked)
            if not seq or ll.mode!=seq[-1]: seq.append(ll.mode)
    print('%s: %s, blocked %s, moved %.2f m, fastest %.2f m/s, now %.2f'%(name,' > '.join(seq),bl-{None},math.hypot(*(q['pos'][:2]-x0)),vm,q['v']),flush=True)
for g,y in((0,0),(1.5,0),(3,0),(3,90),(12,90)): go('fold on %d deg, heading %d'%(g,y),B.WD.slope(g),[(1,0,None),(8,0,'fold')],y,True)
for g in(4,8,12): go('ball at 0.5 m/s onto a ramp of %d deg'%g,B.WD.ramp(g,x0=1.5),[(14,.5,None)],0,False)
go('fold on a landing, 1.5 m from a ramp down of 6 deg and 1.5 m from a drop',B.WD.ramp(6,x0=1.5),[(1,0,None),(4,0,'fold')],180,True,7.0)
