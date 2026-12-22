"""trace a wander run: un.py seed fam mu t0 t1 every [noise]"""
import sys; import os; MK=os.environ.get('MK',os.path.dirname(os.path.dirname(os.getcwd()))); sys.path[:0]=[MK]
import spec; spec.MIN_DEG=min(spec.MIN_DEG,-90)
import math, numpy as np, importlib.util
s_=importlib.util.spec_from_file_location('bll',MK+'/bench/lowlevel.py'); B=importlib.util.module_from_spec(s_); s_.loader.exec_module(B)
kt=float(os.environ.get('KT',1)); B.M.TYRE.update(K=B.M.TYRE['K']*kt,B=B.M.TYRE['B']*kt**.5)      # tread stiffer, same damping ratio
def main():
    seed,fam,mu,t0,t1,ev=int(sys.argv[1]),sys.argv[2],*map(float,sys.argv[3:7])
    LL,M,WD=B.LL,B.M,B.WD
    at=6.0*np.array([math.cos(seed),math.sin(seed)])*(1+.3*(seed%3))
    prog=[(1,0,0),(3.5,1,0),(.7,0,0),(2,0,1),(2,0,-1),(3,1,.6),(2.5,0,0)]
    xml,h=WD.uneven(seed,fam,centre=at,half=9.); r=M.Robot(M.build_xml(xml,mu=mu)); WD.place(r,h); ll=LL.LowLevel(); k=0
    for T,v,w in prog:
        for _ in range(int(T*500)):
            q=r.state(); tau=ll.step(q,v,w,.002,h); r.apply(tau); r.step(); k+=1; c=ll.wbc
            if t0<=q['t']<=t1 and k%int(ev)==0:
                a=math.degrees
                print('%.2f %s x %.2f y %.2f v %.2f/%.2f/%.2f w %.2f/%.2f/%.2f p %.1f r %.1f'%(q['t'],ll.mode,q['pos'][0],q['pos'][1],q['v'],ll.drive.v,v,q['w'],ll.drive.w,w,a(q['pitch']),a(q['roll'])),'mu %.2f slip %+.2f %+.2f'%(c.mu,*c.slip),'load %.0f %.0f'%tuple(c.load),'N %.0f %.0f F%.0f R%.0f'%tuple(r.contact_force(n) for n in('wheelL','wheelR','tipF','tipR')),'f',c.f.round(),'tau',r.tau.round(),'sl %.1f'%a(ll.drive.slope),'q %.2f %.2f'%(q['qF'],q['qR']),'hov',c.hovering,'up',ll.foot.up,'d',ll.foot.dist, ll.blocked or '')
            if q['t']>t1 or abs(q['lean'])>1.2: return
main()
