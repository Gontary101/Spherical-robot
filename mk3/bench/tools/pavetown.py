# the ground as the robot's own map shows it and as it is, along a mission in the town: pavetown.py mission seed out.npz [until s]   (kinematic mission with sensors and the slipping pose of play.py)
import os,sys,math,time; Z=sys.argv[:]; A=os.environ['AUT']; sys.path[:0]=[A,A+'/tools']; import numpy as np
import play, simworld as SW
XS=np.arange(-0.70,2.52,0.02); YS=np.array([0.2,0.078,-0.078,-0.2]); import climb,ride; YS=np.array([ride.HO,ride.YL[0],ride.YR[0],-ride.HO,ride.BESIDE,-ride.BESIDE])
R,H,T_,Q,U=[],[],[],[],[]; X=dict(t0=time.time()); old=SW.KinSim.advance
def save(): np.savez_compressed(Z[3],rows=np.array(R),H=np.array(H,np.float32),T=np.array(T_,np.float32),Q=np.array(Q,np.float32),U=np.array(U,np.float32),XS=XS,YS=YS)
def adv(self,v,w,T,hold=False,request=None):
    r=old(self,v,w,T,hold,request); s=self.est_state()
    if self.height is None: return r
    if not R: print('odometry',[ (k,getattr(o,'mode')) for k,o in vars(self).items() if hasattr(o,'mode') and hasattr(o,'jit')],flush=True)
    d=1 if (v if abs(v)>.01 else self.v)>=0 else -1; c,sn=math.cos(s['yaw']),math.sin(s['yaw']); a,b=d*XS[None,:],YS[:,None]; p=self.plane_xy()
    H.append(self.height(s['pos'][0]+c*a-sn*b,s['pos'][1]+sn*a+c*b)-s['pos'][2]); T_.append(self.w.ground(p[0]+c*a-sn*b,p[1]+sn*a+c*b)-self.w.ground(np.array([p[0]]),np.array([p[1]]))[0])
    ter=P.nav.terrain; i,j=P.nav.map.idx(s['pos'][0]+c*a-sn*b,s['pos'][1]+sn*a+c*b); Q.append(np.maximum(ter.tall_at[i,j],ter.rough[i,j])[:4]); U.append(ter.sure[i,j][:4])
    R.append((self.t,p[0],p[1],self.s['yaw'],v,w,self.v,d))
    if len(R)%600==0: save(); print(len(R),np.round(R[-1],2),'%.0f s'%(time.time()-X['t0']),flush=True)
    return r
SW.KinSim.advance=adv
P=play.Play(Z[1],False,int(Z[2])); r=P.run(float(Z[4]) if len(Z)>4 else 1e9); save(); print({k:v for k,v in r.items() if k not in('log','steps','touches','edge_at_speed')})
