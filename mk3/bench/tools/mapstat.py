"""kerbs with a map that is wrong: mapstat.py PROCS '(heights mm, minus: down)' '(shifts mm)' '(noises mm)' seeds [first seed]"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import multiprocessing as mp
def job(x):
    h,e,n,k=x; g=np.random.default_rng(70+k); r=B.kerb('m','k',abs(h)/1e3,h>0,turn=float(g.uniform(-5,5)),mu=float(g.uniform(.7,.95)),seed=k,noise=True,mapped=(n/1e3,e/1e3,1000*k+abs(h)+e),T=30)
    return x,r['ok'],r['value']+(', side %.0f'%r['num']['side'] if 'side' in r['num'] else ''),r['num']['pitch'],r['num']['vmax'],r['num'].get('x'),r['num']['fell'],r['num']['done'],r['loads'],r['pen_mm'][2]
if __name__=='__main__':
    H,E_,N=[eval(q) for q in a[2:5]]; J=[(h,e,n,k) for h in H for n in N for e in E_ for k in range(int((a+[0])[6]),int((a+[0])[6])+int(a[5]))]
    with mp.Pool(int(a[1])) as P: R=P.map(job,J,chunksize=1)
    print(B.M.tread_name())
    for h in H:
        for n in N:
            print('kerb %+4d mm, noise %d mm: '%(h,n)+' | '.join('edge %+3d: %d of %d'%(e,sum(r[1] for r in R if r[0][:3]==(h,e,n)),int(a[5])) for e in E_)+' | pitch max %.0f, v max %.2f'%(max(r[3] for r in R if r[0][0]==h and r[0][2]==n),max(r[4] for r in R if r[0][0]==h and r[0][2]==n)))
        Q=[r for r in R if r[0][0]==h]; F=np.array([r[8] for r in Q])
        print('   together: inside every rule %d of %d | over it %d, stands safely before it %d, fell %d | tips %.0f %.0f N, side %.0f N, body %.1f mm'%(sum(r[1] for r in Q),len(Q),sum(bool(r[7]) and not r[6] for r in Q),sum(not r[7] and not r[6] for r in Q),sum(bool(r[6]) for r in Q),*F[:,1:].max(0),max(r[9] for r in Q)))
    for r in R:
        if not r[1]: print('  not:',r[0],r[2])
