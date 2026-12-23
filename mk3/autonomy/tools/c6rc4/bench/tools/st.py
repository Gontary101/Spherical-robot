"""one bench street run: where tilt and wheel load peak. st.py kind seed [v]; env TR=t0,t1,every prints a stretch; MAP='(.003,.01)': noise and shift along x of the map (m)"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
D=np.degrees; H=[]; o=B.Log.__init__
def init(self,rows,r,ll): o(self,rows,r,ll); H.append(self)
B.Log.__init__=init
J=[]; FE=[]; so=B.LL.LowLevel.step
def sp(self,*a,**k):
    t=so(self,*a,**k); c=self.wbc; FE.append(max(self.foot.felt)); J.append((list(c.touch),c.hovering,[None if x is None else round(x,2) for x in getattr(c,'lifted',[None,None])],c.f.round(),round(self.drive.v,2),round(self.drive.a,1),round(float(np.degrees(self.drive.slope)),1),round(self.ride.lim,2),round(self.ride.E,2))); return t
B.LL.LowLevel.step=sp
def pk(L,k,n=5):
    y=np.abs(L[k]).copy(); out=[]
    for _ in range(n):
        i=int(y.argmax()); out.append((round(float(L['t'][i]),2),round(float(y[i]),3))); y[max(i-200,0):i+200]=0
    return out
def go(kind,seed,v=1.5):
    H.clear(); J.clear(); FE.clear(); r=B.street('street','x',seed,kind,v,**({'noise':True} if os.environ.get('NOISE')=='1' else {}),mapped=eval(os.environ.get('MAP','None'))); L=H[0]
    print(kind,seed,r['value'],'pitch',[(t,round(float(D(a)),1)) for t,a in pk(L,'pitch')],'roll',[(t,round(float(D(a)),1)) for t,a in pk(L,'roll')],'fw',pk(L,'fw',3),'edge',pk(L,'fe',3),'front',pk(L,'ff',3),'rear',pk(L,'fr',2),'side',pk(L,'fy',3),'load',r['loads'],'edges felt',int((np.diff(FE)>.5).sum()),flush=True)
    if os.environ.get('TR'):
        a,b,e=map(float,os.environ['TR'].split(',')); 
        for i in range(int(a/B.DT),int(b/B.DT),int(e)): print('  %.3f %s x %.2f v %.2f vz %.2f w %.2f z %.3f p %.1f r %.1f fw %4.0f ft %4.0f tau %s q %.2f %.2f'%(L['t'][i],B.MODES[int(L['mode'][i])],L['x'][i],L['v'][i],L['vz'][i],L['w'][i],L['z'][i],-D(L['pitch'][i]),D(L['roll'][i]),L['fw'][i],max(L['ff'][i],L['fr'][i]),[round(float(L[q][i])) for q in ('tl','tr','tf','tb')],L['qF'][i] if 'qF' in B.C else 0,L['qR'][i] if 'qR' in B.C else 0),*J[i])
if __name__=='__main__':
    for s in eval(sys.argv[2]) if '(' in sys.argv[2] else [int(sys.argv[2])]: go(sys.argv[1],s,float(sys.argv[3]) if len(sys.argv)>3 else 1.5)
