"""standing (hold) at random places and headings: stand.py PROCS kind n [seconds]   prints the placements that lean over 15 deg or fall"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees
def job(a):
    kind,k,T=a; g=np.random.default_rng(7000+k); x,y,yaw=*g.uniform(-2.5,2.5,2),g.uniform(-np.pi,np.pi)
    L=B.run([(T,0,0,True)],B.WD.street(kind,k,half=(4,4)),x=x,y=y,yaw=yaw,seed=k,mu=.7,on=True,noise=os.environ.get('NOISE')=='1')
    return k,D(abs(L['roll'][0])),D(np.abs(L['roll']).max()),D(np.abs(L['pitch']).max()),D(np.abs(L['roll'][-500:]).max()),float(np.hypot(L['x'][-1]-x,L['y'][-1]-y))*1e3,int((L['mode']==B.MODES.index('getup')).any()),max(L.depth()[0]),L.loads()[0]
if __name__=='__main__':
    n=int(sys.argv[3]); T=float(sys.argv[4]) if len(sys.argv)>4 else 4.
    with mp.Pool(int(sys.argv[1]),maxtasksperchild=8) as P: R=P.map(job,[(sys.argv[2],k,T) for k in range(n)],chunksize=1)
    for r in R:
        if r[2]>15 or r[6]: print('#%d lean at start %.0f, max %.0f, at the end %.0f, pitch %.0f, moved %.0f mm, fell %d, depth %.1f, load %.0f'%(r[0],r[1],r[2],r[4],r[3],r[5],r[6],r[7],r[8]))
    q=np.array(R); print(sys.argv[2],'tread',os.environ.get('TREAD','best'),'n',n,'fell',int(q[:,6].sum()),'lean start med/max %.1f/%.1f'%(np.median(q[:,1]),q[:,1].max()),'max %.1f'%q[:,2].max(),'moved med/max %.0f/%.0f mm'%(np.median(q[:,5]),q[:,5].max()))
