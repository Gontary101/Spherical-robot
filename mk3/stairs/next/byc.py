# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""byc.py files.npy ...: the climbs of cl.py / dbg/hold.py by total mass, and every climb above the limit along an arm at its root: tip, step, moment, friction, mass"""
import sys,numpy as np; from cl import judge,why; W600=600/570
def mass(sd,load):
    g=np.random.default_rng(int(sd)); g.integers(0,3); return 35.3*(1+.02*g.uniform(-1,1))+load
if __name__=='__main__':
    A=[np.load(f) for f in sys.argv[1:]]; w=max(a.shape[1] for a in A); A=np.concatenate([np.pad(a,((0,0),(0,w-a.shape[1]))) for a in A]); m=np.array([mass(o[112],o[114]) for o in A])
    print('%-12s %5s %7s %5s %10s %6s %5s %6s %5s | %9s %9s %8s | %s'%('total mass','drawn','refused','begun','to the end','inside','hard','rolled','falls','root>600','most N','edge>820','outside, over all climbs of the row'))
    for nm,q in (('below 36.5',m<36.5),('36.5 to 38',(m>=36.5)&(m<38)),('above 38',m>=38),('all',m>0)):
        B=[o for o in A[q] if o[10]!=12]; H=[why(o) if o[10] else '' for o in B]; J=[judge(o)[1] for o in B]; T={}
        for x in sum(J,[]): T[x]=T.get(x,0)+1
        for h in H:
            if h: T[h]=T.get(h,0)+1
        R=[max(o[93],o[94]*W600) for o in B]; print('%-12s %5d %7d %5d %10d %6d %5d %6d %5d | %9d %9.0f %8d | %s'%(nm,q.sum(),q.sum()-len(B),len(B),sum(o[10]==0 for o in B),sum(o[10]==0 and not j for o,j in zip(B,J)),H.count('HARD stop'),sum('rolled' in h for h in H),sum(o[10] in (1,2,4,9) for o in B),sum(r>600 for r in R),max(R+[0]),sum(o[39]>820 for o in B),T))
    print('above 600 / 570 N along an arm at its root (100 Hz):')
    for o,M in sorted(zip(A,m),key=lambda x:-max(x[0][93],x[0][94]*W600)):
        if o[10]!=12 and max(o[93],o[94]*W600)>600: print('  %d  %s arm %4.0f N  step %d %s at %4.1f s | friction %.2f felt %.2f  mass %.1f cargo %.0f | %s'%(o[112],('front','rear')[int(o[92])],o[93+int(o[92])],o[91]//10,('standing in the notch','crossing')[int(o[91]%10)] if o[91]%10<2 else 'mode %d'%(o[91]%10),o[90],o[113],o[64],M,o[114],'to the end' if o[10]==0 else why(o)),judge(o)[1])
    print('not to the end, or outside without the root:')
    for o,M in zip(A,m):
        j=[x for x in judge(o)[1] if x not in ('rootF','rootR')]
        if o[10]!=12 and (o[10] or j) and not max(o[93],o[94]*W600)>600: print('  %d  %s | friction %.2f felt %.2f  mass %.1f cargo %.0f | tread %.0f edge %.0f tip %.0f wheel %.0f side %.0f over %.2f |'%(o[112],'to the end' if o[10]==0 else why(o)+' step %.0f+%.2f'%(o[0],o[12]),o[113],o[64],M,o[114],o[41],o[39],max(o[18:20]),o[30],max(o[24:26]),1e3*max(o[60],o[35])),j)
