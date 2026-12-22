"""reversing: force on the dragging front tip on the flat, then over single steps: rev.py PROCS n"""
import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees
def job(a):
    h,up,ang,v,k=a; g=np.random.default_rng(9500+k)
    w=B.WD.flat() if not h else B.WD.kerb(h/1e3,x0=-5. if up else -1.,depth=4. if up else 5.,yaw=math.radians(ang+g.uniform(-4,4)),far=up)
    L=B.run([(.5,0,0),(1.6/v+2.5,-v,0),(1.5,0,0)],w,yaw=0.,mu=g.uniform(.6,.9),noise=True,seed=k,on=True); i,j=int(1.2/B.DT),int((1.6/v+2.5)/B.DT); tip=L.tip()
    f=L['ff'][i:j]; u=np.maximum(L['fe'],0)
    return h,up,ang,v,L['x'].min(),L.loads(),D(np.abs(L['pitch']).max()),D(np.abs(L['roll']).max()),tip[3],tip[4],f.mean(),np.percentile(f,95),float((f>1).mean()),int((L['mode']==B.MODES.index('getup')).any()),L.ll.blocked,L.depth()[0]
if __name__=='__main__':
    n=int(sys.argv[2]); C=[(0,0,0,v) for v in(.3,.5,1.,1.5)]+[(h,u,a,v) for h in(5,20,40) for u in(1,0) for a in(0,30) for v in(.5,1.)]
    with mp.Pool(int(sys.argv[1]),maxtasksperchild=8) as P: R=P.map(job,[(*c,k) for c in C for k in range(n)],chunksize=1)
    print(B.M.tread_name(),flush=True)
    for c in C:
        Q=[r for r in R if r[:4]==c]; F=np.max([r[5] for r in Q],0)
        print('%2d mm %s %2d deg %.1f m/s back: reached x %.2f..%.2f, wheel %d front %d rear %d side %d N, pitch %.0f roll %.0f, tip exc %.2f landed %.2f, front tip carries mean %.0f N, 95%% %.0f N, touches %.0f%%, body %.1f mm, fell %d, blocked %s'%(c[0],'up' if c[1] else 'down' if c[0] else 'flat',c[2],c[3],min(r[4] for r in Q),max(r[4] for r in Q),*F,max(r[6] for r in Q),max(r[7] for r in Q),max(r[8] for r in Q),max(r[9] for r in Q),np.mean([r[10] for r in Q]),np.mean([r[11] for r in Q]),100*np.mean([r[12] for r in Q]),max(r[15][2] for r in Q),sum(r[13] for r in Q),{r[14] for r in Q}),flush=True)
