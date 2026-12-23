"""Something stuck between wheel and frame, or somebody leaning on a wheel's rim: does it notice, let go and stop?   jams.py PROCS out.json [seed] [quick | soft]
gap: friction of 3 to 90 N m between wheel and frame (90: held fast), left or right, at 0.3 and 1.0 m/s and while standing (then it is told to start), 0 and 4 kg. The force
on what is stuck there is that moment over 0.31 m. rim: a person pushes with 50 N on the outer side of the rim, friction 0.88, in front at the axle's
height, or at the top (there the push alone tips it over: 30 N m against the 32 its weight holds)."""
import sys; a=sys.argv; exec(open('release.py').read().split("if __name__=='__main__'")[0])
import mujoco; M=B.M
ARM=0.31; J=[None]; F=[]; old=M.Robot.step
def step(self):
    d,j=self.d,J[0]; n='wheelR' if j['right'] else 'wheelL'; v,b,f=self.jv[n],self.bid[n],0.
    if not hasattr(self,'own'): self.own=float(self.m.dof_frictionloss[v])
    d.xfrc_applied[b]=0.; self.m.dof_frictionloss[v]=self.own+(j['J'] if d.time>j['at'] else 0.)
    if d.time>j['at']:
        if j['J']: k=(d.efc_type[:d.nefc]==mujoco.mjtConstraint.mjCNSTR_FRICTION_DOF)&(d.efc_id[:d.nefc]==v); f=max(abs(float(d.efc_force[:d.nefc][k].sum()))-self.own,0.)      # (of the step before)
        else:
            V=np.zeros(6); mujoco.mj_objectVelocity(self.m,d,mujoco.mjtObj.mjOBJ_XBODY,b,V,0); ax=d.xmat[b].reshape(3,3)[:,1]*(-1. if j['right'] else 1.); p=ARM*(np.array([0.,0.,1.]) if j['top'] else np.append(self.d.xmat[self.bid['base']].reshape(3,3)[:2,0],0.))+ax*.05
            u=V[3:]+np.cross(V[:3],p); u-=ax*(u@ax); q=-ax*50.-u/max(np.linalg.norm(u),.05)*44.; d.xfrc_applied[b]=[*q,*np.cross(p,q)]; f=ARM*44.
        F.append((d.time,abs(f)/ARM,d.qpos[self.jq[n]]))
    old(self)
M.Robot.step=step
SAID={}; act=B.LL.LowLevel.step                                # what it said, and when first
def step_(self,*q,**k):
    o=act(self,*q,**k); w='jammed' if self.jammed is not None else self.note
    if w and F: SAID.setdefault(w,F[-1][0])
    return o
B.LL.LowLevel.step=step_
def jam(part,name,v,at,**kw):
    F.clear(); SAID.clear(); L=B.run([(1.5,0,0),(8.5,v,0)],on=True,**kw); ll=L.ll; F_=np.array(F); i=np.flatnonzero(np.diff(F_[:,0])<0); t,f,q=F_[i[-1]+1 if len(i) else 0:].T;      # (with cargo it has weighed itself before)
    n=max(int(.01/(t[1]-t[0])),1); f=np.convolve(f,np.ones(n)/n,'same'); T=L['t']; k=T>=t[0]; x=np.hypot(L['x']-L['x'][k][0],L['y']-L['y'][k][0])
    still=k&(np.abs(L['v'])<.02); e=T>T[-1]-1.; go=L['mode']==B.MODES.index('drive'); w=lambda m: float(f[m].max()) if m.any() else 0.
    r=B.row(part,name,B.fell(L)[1]==0 and ({3:'wheel rubs',0:'held'}.get(J[0]['J'],'jammed') in SAID),'',L,v=v); r['value']=json.dumps(dict(jammed=ll.jammed,said={k_:round(v_-J[0]['at'],1) for k_,v_ in SAID.items()},peak=round(w(t-t[0]<.5)),lasting=round(w(t-t[0]>=.5)),last_s=round(w(t>t[-1]-1.)),drawn=round(1e3*ARM*float(np.abs(q-q[0]).max())),way=round(float(x[k].max()),2),stands=round(float(T[still][0]-t[0]),2) if still.any() else None,end=round(float(np.abs(L['v'][e]).max()),2),lean=round(float(D(max(np.abs(L['roll']).max(),np.abs(L['pitch']).max()))),1)))
    return r
B.jam=jam
def one(x): J[0]=x[4]; r=job(x[:4]); r['value']=json.loads(r['value']); r['asked']=x[4]; return r
if __name__=='__main__':
    s0=int(a[3]) if len(a)>3 else 1700; X=[]; quick,soft='quick' in a,'soft' in a
    for v in (0.,.3,1.):
        for right in (0,1):
            for kg in (0,4):
                for Jm in (0,-1,3,6,12,30,90):
                    if quick and (right!=(kg>0) or Jm in (3,12)) or Jm==-1 and v<1 or soft and Jm>3: continue
                    at=4. if v else .5; X.append(((f'gap {Jm} N m' if Jm>0 else '50 N on the rim'+(', at the top' if Jm else ''))+f", {('left','right')[right]}, {v} m/s"+(', 4 kg' if kg else ''),'jam',(v or .3,at),dict(mu=.8,noise=True,seed=s0+len(X),smooth=2.,**(dict(cargo='drawers') if kg else {})),dict(J=max(Jm,0),top=Jm<0,right=right,at=at)))
    R=[]
    with mp.Pool(int(a[1]),maxtasksperchild=8) as P, open(a[2]+'l','w') as fo:
        for r in P.imap(one,X): R.append(r); fo.write(json.dumps(r,default=float)+'\n'); fo.flush(); print('%-34s'%r['case'],'ok ' if r['ok'] else 'NO ',r['value'],'jam',r['jam'],[k for k in worst(r)],'never %.2f body %.1f'%(r['never'],r['body']),flush=True)
    json.dump(R,open(a[2],'w'),default=float)
