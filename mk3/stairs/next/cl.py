# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""cl.py up|down|back rise tread table n seed0 [w] [name=value ...]: randomised climbs in full MuJoCo, one short line each, judged against every hard limit.
env BEGUN=100: n is not used, seeds are drawn upward from seed0 until 100 climbs have BEGUN (refusals at the bottom are counted apart, no seed is left out). SAVE keeps 3 more columns: seed, true friction, cargo.
env N: number of steps (7), STIFF: factor on the tyres' stiffness, SUB: physics steps per control step, TYREC: folder for recordings of the tyres at the edges, QUIET: last line only"""
import sys; from roll import *
LIM=dict(body=(17,1e3,0.),tipwheel=(30,1,383.),tip=(None,1,515.),side=(None,1,80.),edge=(39,1,M.EDGE_LIMIT[0]),tread=(41,1,1440.),over=(60,1e3,.15),rootF=(93,1,600.),rootR=(94,1,570.),rearwheel=(19,1,383.),across=(None,1,300.),never=(95,1,1.),again=(104,1,1.))       # root: force along an arm where it is held, 100 Hz; limits from the calculation of the landings, 22 Dec 23:20 UTC (target 515 for both). rearwheel: the omni-wheels of the rear tip stand on gaps, one of the two may carry all of it. across: in the arm's plane, 15 Hz. Short blows, 100 Hz (roll.py): never = the worst share of what must not be passed at all (sideways 520 N or 190 N m, in the plane 420 N, or 570 N while the motor holds with 60 N m or less); again = how often one passed what may come again and again (260 N, 95 N m, 350 or 480 N, inner wheel side/260 + rest/570), at most once in a climb
def why(o):
    if o[69]>0 and o[10] in (10,3): return 'rolled back %d, caught'%o[69]
    return 'HARD stop' if o[10] in (3,10) and [k for k in judge(o)[1] if k!='over'] else WHY[int(o[10])]           # hard: it stands, but a part went beyond its limit and has to be inspected
def judge(o):
    v=dict(body=o[17]*1e3,tipwheel=o[30],tip=max(o[18],o[19]),side=max(o[24],o[25]),edge=o[39],tread=o[41],over=max(o[60],o[35])*1e3,rootF=o[93],rootR=o[94],rearwheel=o[19],across=max(o[22],o[23]),never=o[95],again=o[104]); return v,[k for k in v if v[k]>LIM[k][2]+1e-6]
def ident(t):
    "controller and table together, 8 digits"
    import hashlib; h=hashlib.sha1()
    for f in ('ctl.py','ctld.py','ctlb.py','grip.py'): h.update(open(os.path.join(HERE,f),'rb').read())
    h.update(open(t,'rb').read()); return h.hexdigest()[:8]
if __name__=='__main__':
    K=dict(a.split('=') for a in sys.argv if '=' in a); A=[a for a in sys.argv[1:] if '=' not in a]
    dn,r,t,n,s0,w=A[0]!='up',float(A[1])*1e-3,float(A[2])*1e-3,int(A[4]),int(A[5]),float(A[6]) if len(A)>6 else 1.; NS=int(os.environ.get('N','7')); SD=[int(v) for v in os.environ.get('SEEDS','').split(',') if v]; BG=int(os.environ.get('BEGUN','0')); n=10*BG if BG else len(SD) or n; q=os.environ.get('QUIET')
    P=np.atleast_2d(np.load(A[3])); P=np.hstack([P,np.repeat(SEEDB[None,P.shape[1]:],len(P),0)]) if A[0]=='back' else P if dn else C.grow(P); P=np.repeat(P,3,0) if len(P)==1 else P.copy()
    for k,v in K.items(): P[:,4*C.NK+dict(up=GN,down=GD,back=GB)[A[0]].index(k)]=float(v)
    def one(k):
        k=SD[k]-s0 if SD and k>=0 else k; f=dict(up=Flight,down=Down,back=Back)[A[0]](r,t,n=NS,jitter=.005*w,seed=s0+k); f.sample(np.random.default_rng(s0+k),w); o,_=f.run(P,T=.02 if k<0 else 80.); g=o[10]==0; v,b=judge(o); p=f.par
        if k<0: return
        if TYREC: np.savez_compressed('%s/%s_%dx%d_%d.npz'%(TYREC,A[0],round(r*1e4),round(t*1e3),s0+k),tyr=f.tyr.astype(np.float32),ok=g,mass=p['mass'],mu=p['mu'],Xr=f.Xr,Hr=f.Hr)
        return np.r_[o,s0+k,p['mu'],p['load']],b,g,'%d %-5s %d+%.2f %4.1fs | edge %4.0f N %4.1f mm | tread %4.0f | tip wheel %3.0f tip %3.0f side %2.0f over %.2f (light %.2f) v %.2f | root %.0f/%.0f Nm %.0f/%.0f N | body %.1f | pitch %3.0f..%2.0f lean %3.1f | rms %2.0f | edges %+.0f %+.0f %+.0f | m %.1f mu %.2f felt %.2f %s'%(s0+k,'VALID' if g and not b else 'ok' if g else 'BAD',o[0],o[12],o[1],v['edge'],o[40]*1e3,v['tread'],v['tipwheel'],v['tip'],v['side'],v['over'],o[34]*1e3,o[37],o[82],o[85],o[84],o[87],v['body'],math.degrees(o[3]),math.degrees(o[2]),math.degrees(o[4]),max(o[5:9]),o[61],o[62],o[63],p['mass'],p['mu'],o[64],','.join(b) if g else why(o))
    J=int(os.environ.get('J','1'))
    if J>1:
        import multiprocessing as mp; one(-1); pool=mp.get_context('fork').Pool(J); it=(x for c in range(0,n,4*J) for x in pool.map(one,range(c,min(c+4*J,n)),1)) if BG else pool.imap(one,range(n))                       # compiled once, then forked
    else: it=map(one,range(n))
    ok=va=NV=0; W=[]; bad={}; ALL=[]
    for o,b,g,line in it:
        ok+=g; va+=g and not b; NV+=bool(g and not b and o[39]>540); ALL.append(o)
        if g: W.append(o)
        for x in (b if g else [why(o)]): bad[x]=bad.get(x,0)+1
        if not q: print(line,flush=True)
        if BG and sum(x[10]!=12 for x in ALL)==BG: break
    n=len(ALL)
    if os.environ.get('SAVE'): np.save(os.environ['SAVE'],np.array(ALL))
    W=np.array(W) if W else np.zeros((1,115))
    A_=np.array(ALL); rf=int((A_[:,10]==12).sum()); print('COUNT begun %d (refused at the bottom %d) | to the end %d | inside every limit %d | not to the end: %s | root of an arm above 515 N (target): %d'%(n-rf,rf,ok,va,{k:v for k,v in bad.items() if k not in LIM and k!='refused'},(A_[:,87]>515).sum()))
    print('COUNT by true friction: '+' | '.join('%s: drawn %d, refused %d, begun %d, to the end %d'%(t_,len(x),(x[:,10]==12).sum(),(x[:,10]!=12).sum(),(x[:,10]==0).sum()) for t_,x in (('below .60',A_[A_[:,113]<.6]),('.60 to .66',A_[(A_[:,113]>=.6)&(A_[:,113]<.66)]),('.66 to .70',A_[(A_[:,113]>=.66)&(A_[:,113]<.7)]),('.70 to .75',A_[(A_[:,113]>=.7)&(A_[:,113]<.75)]),('from .75',A_[A_[:,113]>=.75])) if len(x))+' | seeds %d to %d'%(A_[0,112],A_[-1,112]))
    print('%s %gx%g: %d of %d to the end, %d valid (edge limit %.0f N; 540 until 22 Dec: %d of them above that) | completed: edge median %.0f worst %.0f N, tip wheel %.0f, side %.0f, over %.2f (below 15 N %.2f), body %.1f mm, %.1f s | arm at its root, raw/100 Hz: bending %.0f/%.0f N m (120), sideways %.0f/%.0f, along %.0f/%.0f N (515), contact raw %.0f | short blows, 100 Hz: in the plane %.0f N, sideways %.0f N, %.0f N m at the root, inner wheel %.2f; climbs with one above the repeated line: %d | not valid or failed: %s | %s, controller %s'%(A[3],r*1e3,t*1e3,ok,n,va,M.EDGE_LIMIT[0],NV,np.median(W[:,39]),W[:,39].max(),W[:,30].max(),W[:,24:26].max(),np.maximum(W[:,60],W[:,35]).max()*1e3,W[:,34].max()*1e3,W[:,17].max()*1e3,W[:,1].mean(),W[:,82].max(),W[:,85].max(),W[:,83].max(),W[:,86].max(),W[:,84].max(),W[:,87].max(),W[:,26:28].max(),W[:,96:98].max(),W[:,98:100].max(),W[:,102:104].max(),W[:,100:102].max(),(W[:,104]>0).sum(),bad,M.tread_name(),ident(A[3])))
