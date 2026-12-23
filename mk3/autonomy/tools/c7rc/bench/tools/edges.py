"""edge loads above a limit in street runs, one line each: edges.py kind '(seeds)' v limit   (dz: rise of the axle's ground 6 cm before to 6 cm after, mm)"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
D=np.degrees; H=[]; J=[]; o=B.Log.__init__; so=B.LL.LowLevel.step; YS=np.array([.066,.08,.104])
def init(self,rows,r,ll): o(self,rows,r,ll); H.append(self)
def sp(self,s,vc,wc,dt,h,*x,**k):
    t=so(self,s,vc,wc,dt,h,*x,**k); c,n=math.cos(s['yaw']),math.sin(s['yaw']); g=np.sign(s['v']) or 1.
    X=s['pos'][0]+c*np.array([-.09,.09])[:,None]*g; Y=s['pos'][1]+n*np.array([-.09,.09])[:,None]*g
    z=[h(X-n*q*YS,Y+c*q*YS) for q in(1,-1)]
    J.append((s['v'],self.ride.lim,self.drive.v,self.ride.E,-D(s['pitch']),D(s['roll']),D(s['roll_rate']),s['vz'],*[1e3*float((y[1]-y[0]).max()) for y in z],list(self.wbc.touch),self.ride.down,*[self.wbc.f[0:2].sum()])); return t
B.Log.__init__=init; B.LL.LowLevel.step=sp
for seed in eval(a[2]):
    H.clear(); J.clear(); B.street('street','x',seed,a[1],float(a[3]),noise=True); L=H[0]; e=np.array(L['fe']).copy()
    while e.max()>float(a[4]):
        i=int(e.argmax()); j=J[max(i-8,0)]; print('#%d %.2f s edge %4d N | 16 ms before: v %.2f (map allows %.2f, ref %.2f) E %.2f pitch %.1f roll %.1f rate %.0f/s vz %.2f | step left %.0f right %.0f mm | touch %s push %d wheels %d N'%(seed,L['t'][i],e[i],*j),flush=True); e[max(i-60,0):i+60]=0
