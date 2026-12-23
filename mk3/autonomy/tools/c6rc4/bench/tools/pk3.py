# where the 100 Hz peaks on the front tip are in slab runs: pk2.py seeds   env SN
import os,sys; Z_=sys.argv[:]; os.chdir(os.environ['SN']+'/bench/tools'); sys.argv=['release.py']; src=open('release.py').read().split("if __name__=='__main__'")[0]; exec(src)
import multiprocessing as mp
H=[]; _o=B.Log.summary if hasattr(B.Log,'summary') else None
def go(s):
    x=[c for c in cases('slabs',s,1)][0]; I0=B.Log.__init__
    def ini(self,*a,**k): I0(self,*a,**k); H.append(self)
    B.Log.__init__=ini; Q=[]; uf=B.LL.LowLevel.step
    def st(self,s_,v,w,dt,h,*a,**k):
        r=uf(self,s_,v,w,dt,h,*a,**k); Q.append((s_['v'],self.ride.lim,self.ride.v_near,self.ride.v_feel,self.drive.v,int(self.foot.up[0]),int(self.foot.up[1]),self.foot.felt[0],int(self.wbc.touch[0]),self.foot.fast)); return r
    B.LL.LowLevel.step=st
    r=getattr(B,x[1])('m','b',*x[2],**x[3]); L=H[-1]; o=np.abs(L.arm_series(100)); out=[]
    out.append('== #%d %s never %.2f again %d'%(s,r['value'],r['loads']['never'] if 'never' in r['loads'] else L.blows()['never'],L.blows()['again']))
    BL=B.BLOW; hard=np.abs(np.stack([L['tf'],L['tb']],1))>60; inn=o[:,2:,1]/BL['side'][0]+np.hypot(o[:,2:,0],o[:,2:,2])/BL['inner']
    lim=np.where(hard,BL['hard'][0],BL['soft'][0]); q=np.stack([o[:,:2,1]/BL['side'][0],o[:,:2,2]/lim,inn]); n=len(q[0]); Q=Q[-n:]
    for k in (0,1):
        z=q[:,:,k].max(0).copy()
        for _ in range(9):
            i=int(z.argmax())
            if z[i]<0.9: break
            w=int(q[:,i,k].argmax()); out.append(' %s tip %s %.2f t %.2f x %.2f v %.2f cmd %.2f w %.2f lim %.2f: tip along %.0f side %.0f across %.0f | inner %.0f %.0f %.0f, tau %.0f, p %.1f lean %.1f lifted %d%d'%('front' if k==0 else 'rear',('side','across','inner')[w],z[i],L['t'][i],L['x'][i],L['v'][i],Q[i][4],L['w'][i],Q[i][1],*o[i,k],*o[i,2+k],L['tf' if k==0 else 'tb'][i],-math.degrees(L['pitch'][i]),math.degrees(L['roll'][i]),Q[i][5],Q[i][6])); z[max(i-50,0):i+50]=0
    return chr(10).join(out)
if __name__=='__main__':
    with mp.Pool(int(Z_[2]) if len(Z_)>2 else 4) as P:
        for l in P.imap(go,map(int,Z_[1].split(','))): print(l,flush=True)
