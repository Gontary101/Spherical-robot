"""lean.py kind seed v t0 t1 : ground under the two tyres' crowns, shoulder height, yaw, speed"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
kind,seed,v,t0,t1=a[1],int(a[2]),float(a[3]),float(a[4]),float(a[5]); J=[]
so=B.LL.LowLevel.step; HH=[None]
def sp(self,s,vc,wc,dt,h,*x,**k):
    t=so(self,s,vc,wc,dt,h,*x,**k); HH[0]=h
    if t0<s['t']<t1: J.append((s['t'],s['v'],s['w'],-math.degrees(s['pitch']),math.degrees(s['roll']),*s['pos'][:2],s['yaw'],self.drive.v,vc,wc,self.mode))
    return t
B.LL.LowLevel.step=sp; o=B.run
B.run=lambda prog,*A,**k: o(prog,*A,until=lambda q:q['t']>t1,**k)
try: B.street('street','x',seed,kind,v,noise=True)
except Exception as e: print(repr(e))
Y=np.array([-.30,-.25,-.2,-.15,-.1,-.05,0,.05,.1,.15,.2,.25,.3])
print('ground (mm, against the lowest) across the robot, right to left, y =',Y.tolist())
for j in J[::40]:
    c,n=math.cos(j[7]),math.sin(j[7]); z=np.asarray(HH[0](j[5]-n*Y,j[6]+c*Y))*1e3
    print('%.2f v %.2f w %.2f p %.1f r %.1f ref %.2f cmd %.2f %.2f %s x %.2f y %.2f yaw %.0f |'%(*j[:5],*j[8:11],j[11],j[5],j[6],math.degrees(j[7])),(z-z.min()).round().astype(int).tolist())
