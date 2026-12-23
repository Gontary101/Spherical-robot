"""why a tip hits: tiphit.py kind seed v t0 t1 [every]   per step the front (or, back=1, rear) tip: load, ground under it and 4, 8, 12 cm ahead relative to it (mm, both wheels), lift, touch"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
kind,seed,v,t0,t1=sys.argv[1],int(sys.argv[2]),float(sys.argv[3]),float(sys.argv[4]),float(sys.argv[5]); ev=int(sys.argv[6]) if len(sys.argv)>6 else 2; bk=os.environ.get('back')=='1'
_,h=B.WD.street(kind,seed,half=(12.0,6.0)); so=B.LL.LowLevel.step; J=[]; R=[]
W=B.LL.W; import climb
mr=B.M.Robot.__init__
def mi(self,*a,**k): mr(self,*a,**k); R.append(self)
B.M.Robot.__init__=mi
def sp(self,s,v_,w_,dt,height,**k):
    t=so(self,s,v_,w_,dt,height,**k); r=R[-1]
    if t0<=s['t']<=t1 or t0<=r.d.time<=t1:
        q=r.state(); p=r.d.xpos[r.bid['tipR' if bk else 'tipF']]; c,sn=math.cos(q['yaw']),math.sin(q['yaw']); u=np.array([0,.02,.04,.08,.12,.16])*(-1 if q['v']<0 else 1); g=[]
        for y in climb.Footing.YS[[6,7] if bk else [4,5]]: g.append((1e3*(h(p[0]+c*u-sn*y,p[1]+sn*u+c*y)-p[2]+W.TR)).round(0).astype(int).tolist())
        J.append('%.3f v %.2f pitch %.1f roll %.1f | load %4.0f side %4.0f | ground minus tip %s %s | lift %s touch %s hover %d q %.2f up %s vn %.2f'%(r.d.time,q['v'],-math.degrees(q['pitch']),math.degrees(q['roll']),r.loads()[2 if bk else 1],r.loads()[3],*g,[None if x is None else round(float(x),2) for x in self.wbc.lifted],self.wbc.touch,self.wbc.hovering,q['qR' if bk else 'qF'],self.foot.up,self.wbc.vn[1 if bk else 0]))
    return t
B.LL.LowLevel.step=sp
if t1<30:
    o=B.run
    def run(prog,*a,**k): return o(prog,*a,until=lambda q: q['t']>t1,**k)
    B.run=run
try: B.street('street','x',seed,kind,v,**({'noise':True} if os.environ.get('NOISE')=='1' else {}))
except Exception as e: print(repr(e))
print('\n'.join(J[::ev]))
