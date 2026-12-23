"""every N-th step of a bench case from t0 to t1, with slope, tip heights and touch: hand.py part 'name' t0 t1 N"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
part,name,t0,t1,n=sys.argv[1],sys.argv[2],*map(float,sys.argv[3:6]); k=[0]; so=B.LL.LowLevel.step; D=math.degrees
def step(self,s,*a,**kw):
    t=so(self,s,*a,**kw); k[0]+=1; c=self.wbc
    if t0<=s['t']<=t1 and k[0]%int(n)==0:
        ta=math.tan(self.alpha); h=[]
        for q,fr in((s['qF'],True),(s['qR'],False)):
            x,z=B.LL.W.tip_xz(q,fr); cc,sn=math.cos(s['pitch']),math.sin(s['pitch']); X,Z=cc*x+sn*z,-sn*x+cc*z; h.append(1e3*(Z+B.LL.W.R-B.LL.W.TR-ta*X))
        print('%.3f %s x %.3f v %.2f ph %.1f slope %.1f high %.0f %.0f touch %s hov %d lift %s vn %.2f %.2f f %s tau %s q %.2f %.2f'%(s['t'],self.mode,s['pos'][0],s['v'],-D(s['pitch']),D(self.alpha),*h,''.join('FT'[int(x)] for x in c.touch),c.hovering,[None if x is None else round(float(x),2) for x in getattr(c,'lifted',[None]*2)],*c.vn,c.f[[0,1,2,4]].round(),np.round(t),s['qF'],s['qR']))
    return t
B.LL.LowLevel.step=step; B.show=lambda r: print(r['name'],r['value'])
for j in B.jobs(part,None,0,os.environ.get('CARGO')):
    if j[1][1]==name: B.show(B.one(j)) if hasattr(B,'one') else None
