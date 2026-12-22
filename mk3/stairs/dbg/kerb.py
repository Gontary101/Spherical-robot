import sys,time; sys.path.insert(0,__import__('os').path.dirname(__import__('os').path.dirname(__import__('os').path.abspath(__file__))))
from fast import *
# the robot rolled by hand over a 40 mm kerb (plain box) and a rounded one: largest load per wheel, excess
for nose in (0.,.009):
  for law in (0,1):
    T=WD.Terrain().box(1.6,0,1.,1.5,.04,.05,nose=nose); xml,h=T.out(); r=M.Robot(M.build_xml(xml,mu=.8)); m,d=r.m,r.d
    if not law: r.tread.law=lambda: r.tread.kind[:d.ncon].fill(0)
    WD.place(r,h,.1,0,0); ex=np.zeros(3); el=np.zeros(2); sk=0.; t0=time.time(); K=2500; kk=set()
    for k in range(K):
        s=r.state(); tq=np.clip(20*(.45-s['v']),-25,25); r.apply([tq,tq,-60*(s['qF']-.3)*0+0,0]); r.step(); 
        if k>300:
            e=r.depth(); w_=int(np.argmax(r.load[:,1])); c=d.contact
            if law and e[0]>ex[0]+1e-4 and e[0]>5e-4: print('   ',k,'excess %.2f'%(e[0]*1e3),'load now/held',np.round(r.load.ravel()),'kind',np.round(r.tread.kind[:d.ncon],2),'x',np.round(-c.dist*1e3,1),'lean %.1f'%math.degrees(s['lean']))
            r.load_=0
        if k>300: ex=np.maximum(ex,e); el=np.maximum(el,r.edge_loads()); sk=max(sk,r.sink)
    print('nose %g law %d: x %.2f z %.3f | tyre beyond its law %.2f mm, whole compression %.1f mm, on an edge %.0f %.0f N, loads %s, %.0f us per step'%(nose,law,d.qpos[0],d.qpos[2],ex[0]*1e3,sk*1e3,*el,np.round(r.loads()),(time.time()-t0)/K*1e6))
