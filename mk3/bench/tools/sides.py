"""side loads of the tips above a limit (15 Hz) in street runs, one line each: sides.py kind '(seeds)' v limit"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
D=np.degrees; H=[]; J=[]; o=B.Log.__init__; so=B.LL.LowLevel.step
def init(self,rows,r,ll): o(self,rows,r,ll); H.append(self)
def sp(self,s,vc,wc,dt,h,*x,**k):
    t=so(self,s,vc,wc,dt,h,*x,**k); c=self.wbc
    J.append((s['v'],vc,s['w'],self.drive.w,-D(s['pitch']),D(s['roll']),D(s['roll_rate']),'%s %s'%tuple('down' if q else 'up' for q in c.touch),c.hovering,self.turning>0,self.ride.down,self.ride.out,'%d %d'%(c.f[2],c.f[4]),[None if q is None else 1 for q in getattr(c,'lifted',[0,0])])); return t
B.Log.__init__=init; B.LL.LowLevel.step=sp
for seed in eval(a[2]):
    H.clear(); J.clear(); B.street('street','x',seed,a[1],float(a[3]),noise=True); L=H[0]; y=0.; e=[]
    for f in L['fy']: y+=(1-math.exp(-2*math.pi*15*B.DT))*(f-y); e.append(y)
    e=np.array(e); print('#%d highest %.0f N'%(seed,e.max()),flush=True)
    while e.max()>float(a[4]):
        i=int(e.argmax()); k=max(i-15,0); j=J[k]; print('  %.2f s side %3d N (now %d) front %d rear %d | 30 ms before: v %.2f of %.2f w %.2f (wanted %.2f) pitch %.1f roll %.1f rate %.0f | tips %s hover %s turning %s push %s out %s plan %s lifted %s'%(L['t'][i],e[i],L['fy'][i],L['ff'][i],L['fr'][i],*j),flush=True); e[max(i-100,0):i+100]=0
