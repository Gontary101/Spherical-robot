"""rolls away? awaytab.py PROCS '(slopes)' 'conditions'   lies folded on a slope or is pushed over while it stands; metres until it stands on its arms again (AWAY: not within 10 s)
conditions: list of dicts for bench.run, 'F': pushed downhill with F newtons for 0.4 s instead of lying there"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
D=np.degrees; HD=(0,30,60,75,90,105,120,150,180,270)
def job(x):
    g,k,y=x; k=dict(k); F=k.pop('F',0); t0=1. if F else 0.
    L=B.run([(t0,0,0),(10.,0,0,False,'unfold')] if F else [(10.,0,0,False,'unfold')],B.WD.slope(g),yaw=math.radians(y),standing=bool(F),on=True,push=(1.,.4,-F,0) if F else None,until=lambda q:abs(q['v'])>7 or abs(q['pos'][0])>25,**k)
    m=L['mode']; fell=bool((m==B.MODES.index('getup')).any()) or not F; ok=int(m[-1])==B.MODES.index('drive') and L['speed'][-1]<.1 and L['t'][-1]>9
    return x,fell,ok,float(np.hypot(L['x']-L['x'][0],L['y']-L['y'][0]).max()),L['speed'].max(),L['fw'].max()
if __name__=='__main__':
    K=eval(a[3]); J=[(g,k,y) for k in K for g in eval(a[2]) for y in HD]
    with mp.Pool(int(a[1]),maxtasksperchild=16) as P: R=P.map(job,J,chunksize=1)
    print(B.M.tread_name()); print('heading    '+''.join('%8d'%y for y in HD)+'   (~: was pushed, did not fall)')
    for i in range(0,len(R),len(HD)):
        q=R[i:i+len(HD)]; print('%4.0f deg   '%q[0][0][0]+''.join('%8s'%(('%.1f'%r[3] if r[2] else 'AWAY')+('' if r[1] else '~')) for r in q)+'   fastest %.1f m/s, wheel %.0f N  %s'%(max(r[4] for r in q),max(r[5] for r in q),q[0][0][1]),flush=True)
