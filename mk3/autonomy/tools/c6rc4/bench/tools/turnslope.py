"""turning in place on a slope: turnslope.py PROCS '(slopes)' '(mus)' [w]   yaw rate reached after 1 s, by heading against the slope (0 up, 180 down) and direction"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees; HD=((0,1),(30,1),(60,1),(60,-1),(90,1),(90,-1),(120,1),(120,-1),(150,1),(150,-1),(180,1)); W=float(a[4]) if len(a)>4 else .8
def job(x):
    g,mu,(y,d)=x; L=B.run([(1.5,0,0),(3.,0,W*d)],B.WD.slope(g),yaw=math.radians(y),mu=mu); i=int(1.5/B.DT); yaw=np.unwrap(L['yaw'])
    return x,D(yaw[-1]-yaw[i])*d,1e3*np.hypot(L['x']-L['x'][i],L['y']-L['y'][i])[i:].max(),D(np.abs(L['roll']).max()),L['ff'].max(),len(L['t'])<4.4/B.DT
if __name__=='__main__':
    J=[(g,m,h) for g in eval(a[2]) for m in eval(a[3]) for h in HD]
    with mp.Pool(int(a[1]),maxtasksperchild=16) as P: R=P.map(job,J,chunksize=1)
    print(B.M.tread_name(),'asked %.1f rad/s for 3 s = %.0f deg; turned (drift mm)'%(W,D(W*3))); print('slope  mu '+''.join('%12s'%('%d%s'%(h,'+' if d>0 else '-')) for h,d in HD))
    for i in range(0,len(R),len(HD)): print('%4.0f %4.1f '%R[i][0][:2]+''.join('%12s'%('TIPS' if r[5] else '%.0f (%.0f)'%(r[1],r[2])) for r in R[i:i+len(HD)]),flush=True)
