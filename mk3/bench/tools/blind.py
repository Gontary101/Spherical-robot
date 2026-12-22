"""an edge up across the path that the map does not show: blind.py '(15,22,30)' '(.3,.6)' '(0,30)'   (mm, m/s, heading of the edge in deg)
start: the leading tip 1 cm before the edge, or 0.8 m before it; forwards and backwards. FEEL=0: without the reflex"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
WD=B.WD; D=np.degrees
if os.environ.get('FEEL')=='0': B.LL.C.Footing.STUCK=9e9
def one(h,v,ang,d,near,seed=0):
    c,n=math.cos(math.radians(ang)),math.sin(math.radians(ang)); T=WD.Terrain(); T=T.box(3.0*d,0,3.0,3.0,h) if ang==0 else None
    if T is None: xml,f=WD.kerb(h,True,ang) if d>0 else (None,None)
    else: xml,f=T.out()
    if xml is None: return None
    r=B.M.Robot(B.M.build_xml(xml,mu=.7)); flat=lambda x,y:0*(np.asarray(x)+np.asarray(y)); x0=-d*(.60+(.01+.12*math.tan(math.radians(ang)) if near else .8)); WD.place(r,flat,x0)
    ll=B.LL.LowLevel(); est,sen=B.E.Estimator(),B.M.Sensors(r,seed); al=1-math.exp(-2*math.pi*15*B.DT); lp=np.zeros(4); F=lp.copy(); p=ro=0.; up=0; tx=None
    for i in range(int((1.0+3.5/v)/B.DT)):
        s=est.update(sen.read(),ll.alpha); t=i*B.DT; r.apply(ll.step(s,d*v if t>.6 else 0,0,B.DT,flat)); r.step(); q=r.state()
        lp+=al*(np.array(r.loads())-lp); F=np.maximum(F,lp); p=max(p,abs(q['pitch'])); ro=max(ro,abs(q['lean'])); up+=bool(getattr(ll.foot,'felt',[0,0])[0 if d>0 else 1]>0)
        if q['pos'][0]*d>.8: tx=t-.6; break
    print('%2.0f mm %.1f m/s %2.0f° %s %s: %s, pitch %.0f lean %.0f, tips %d %d side %d wheel %d, tip up by feel %.2f s'%(h*1e3,v,ang,'forwards ' if d>0 else 'backwards','tip at it' if near else 'run-up   ','over it after %.1f s'%tx if tx else 'STUCK at x %.2f'%(q['pos'][0]*d),D(p),D(ro),*F[1:],F[0],up*B.DT),flush=True)
if __name__=='__main__':
    for h in eval(a[1]):
        for v in eval(a[2]):
            for g in eval(a[3]):
                for d in(1,-1):
                    for k in(1,0): one(h/1e3,min(v,.5) if d<0 else v,g,d,k)
