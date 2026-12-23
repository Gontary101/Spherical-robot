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
    c=np.maximum(o[:,0,2],o[:,0,1]*1.5).copy(); n=len(c); Q=Q[-n:]
    if len(Z_)>2:
        c2=c.copy()
        for _ in range(40):
            i=int(c2.argmax())
            if c2[i]<300: break
            out.append(' t %.2f x %.2f v %.2f cmd %.2f lim %.2f: across %.0f side %.0f, tau %.0f, up %d%d felt %.2f fast %d, 15 Hz along %.0f'%(L['t'][i],L['x'][i],L['v'][i],Q[i][4],Q[i][1],o[i,0,2],o[i,0,1],L['tf'][i],Q[i][5],Q[i][6],Q[i][7],Q[i][9],np.abs(L.arm_series(15)[i,0,0])))
            if c2[i]>450:
                for j in list(range(i-100,i+8,9)):
                    out.append('      t %.3f z %.3f v %.2f p %.1f lean %.1f qF %.2f qR %.2f tau %.0f %.0f w %.0f %.0f across %.0f ff %.0f fr %.0f'%(L['t'][j],L['z'][j],L['v'][j],-math.degrees(L['pitch'][j]),math.degrees(L['roll'][j]),L['qF'][j],L['qR'][j],L['tf'][j],L['tb'][j],L['tl'][j],L['tr'][j],o[j,0,2],L['ff'][j],L['fr'][j]))
            c2[max(i-25,0):i+25]=0
        return chr(10).join(out)
    for _ in range(3):
        i=int(c.argmax()); 
        if c[i]<330: break
        out.append(' peak %.0f N at t %.2f x %.2f'%(c[i],L['t'][i],L['x'][i])); c[max(i-250,0):i+250]=0
        for j in list(range(i-60,i+13,8)):
            if 0<=j<n: out.append('   t %.3f x %.3f z %.3f v %.2f (cmd %.2f lim %.2f near %.2f feel %.2f) pitch %.1f lean %.1f qF %.2f tau %.0f w %.0f %.0f across %.0f along %.0f side %.0f up %d%d felt %.2f touch %d fast %d'%(L['t'][j],L['x'][j],L['z'][j],L['v'][j],Q[j][4],Q[j][1],Q[j][2],Q[j][3],-math.degrees(L['pitch'][j]),math.degrees(L['roll'][j]),L['qF'][j],L['tf'][j],L['tl'][j],L['tr'][j],*L.arm_series(100)[j,0][[2,0,1]],Q[j][5],Q[j][6],Q[j][7],Q[j][8],Q[j][9]))
    return '\n'.join(out)
if __name__=='__main__':
    with mp.Pool(int(Z_[2]) if len(Z_)>2 else 4) as P:
        for l in P.imap(go,map(int,Z_[1].split(','))): print(l,flush=True)
