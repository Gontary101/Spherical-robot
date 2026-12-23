# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"marks.py folder: the marks of the second proof (handoff/stairs.md) against what proof.sh left in the folder; exit code 1 if one is missed"
import sys,os,re,numpy as np; from cl import judge,why
O=sys.argv[1]; H=[np.load('%s/%d.npy'%(O,k)) for k in (6,7)]; D={n:np.load('%s/%d.npy'%(O,k)) for n,k in (('A',4),('B1',1),('B2',2),('B3',3),('D',5))}; miss=0
S={}
for n,A in D.items():
    b=[o for o in A if o[10]!=12]; w=[why(o) for o in b]; S[n]=dict(begun=len(b),end=sum(o[10]==0 for o in b),inside=sum(o[10]==0 and not judge(o)[1] for o in b),hard=w.count('HARD stop'),rolled=sum(o[69]>0 for o in b),fell=sum(o[10] in (1,2,4,9) for o in b),arms=sum(o[10]==13 for o in b),refused=len(A)-len(b))
    s=S[n]; s['bad']=[(int(o[112]),round(o[113],2),x) for o,x in zip(b,w) if o[10]!=0]; s['out']=[(int(o[112]),judge(o)[1]) for o in b if o[10]==0 and judge(o)[1]]
    print('%-2s seeds %d to %d: drawn %d, refused %d | begun %d, to the end %d, inside every limit %d | HARD stop %d, rolled back %d, fell %d'%(n,A[0,112],A[-1,112],len(A),s['refused'],s['begun'],s['end'],s['inside'],s['hard'],s['rolled'],s['fell']))
    for x in s['bad']: print('     not to the end: seed %d, friction %.2f: %s'%x)
    for x in s['out']: print('     outside a limit: seed %d: %s'%(x[0],', '.join(x[1])))
T=open(O+'/proof.txt').read(); C=[l for l in T.split('\n') if ' on tread ' in l]; Cs=re.findall(r'stayed there: (\d+) of (\d+) \(refused at the bottom (\d+)\)',T); cb=[float(re.search(r'friction ([.0-9]+)',l).group(1)) for l in C if 'refused' not in l]
print('C  stopped and stayed:',', '.join('%s of %s (refused %s)'%x for x in Cs))
A=np.concatenate([x[:,:115] for x in list(D.values())+H]); ok=A[:,10]!=12
for lo,hi in ((0,.6),(.6,.66),(.66,.7),(.7,.75),(.75,2)):
    q=(A[:,113]>=lo)&(A[:,113]<hi); print('true friction %.2f to %.2f: drawn %3d, refused %3d, begun %3d, to the end %3d, inside %3d'%(lo,hi,q.sum(),(q&~ok).sum(),(q&ok).sum(),(A[q&ok,10]==0).sum(),sum(o[10]==0 and not judge(o)[1] for o in A[q&ok])))
def m(t,v,good):
    global miss; miss+=not good; print('%-6s %s: %s'%('MET' if good else 'MISSED',t,v))
m('B1 100 begun, inside every limit at least 90',S['B1']['inside'],S['B1']['begun']==100 and S['B1']['inside']>=90)
m('B1 not to the end at most 2',S['B1']['begun']-S['B1']['end'],S['B1']['begun']-S['B1']['end']<=2)
for n in ('B2','B3'): m(n+' 30 begun, inside at least 27',S[n]['inside'],S[n]['begun']==30 and S[n]['inside']>=27)
m('A nobody rolled back',S['A']['rolled'],S['A']['rolled']==0)
m('HARD stops in A, B1, D: 0',S['A']['hard']+S['B1']['hard']+S['D']['hard'],S['A']['hard']+S['B1']['hard']+S['D']['hard']==0)
m('arms touch in any block: 0',sum(s['arms'] for s in S.values()),sum(s['arms'] for s in S.values())==0)
m('C all that began stay',Cs,len(Cs)==2 and all(a==b for a,b,_ in Cs))
m('D 20 begun, 0 falls, nobody rolled back',(S['D']['fell'],S['D']['rolled']),S['D']['begun']==20 and S['D']['fell']+S['D']['rolled']==0)
m('D at least 17 to the end and inside',S['D']['inside'],S['D']['inside']>=17)
q=A[:,113]>=.75; m('refused with true friction from .75 on at most 3 %%','%d of %d'%((q&~ok).sum(),q.sum()),(q&~ok).sum()<=.03*q.sum())
u=int(((A[:,113]<.6)&ok).sum())+sum(x<.6 for x in cb); m('climbs begun below .60 true friction at most 2',u,u<=2)
R=sum(int((x[:,10]==12).sum()) for x in H); H=np.concatenate([x[x[:,10]!=12] for x in H]); w=[why(o) for o in H]; ask=H[:,88]>0; land=ask&(H[:,80]<0)&(H[:,10]==0); st=ask&(H[:,80]>=0)
print('C3 C4 drawn %d, refused %d | begun %d, asked %d, stood in a notch %d (after %.1f s at most, %.0f mm further on at most), onto the landing %d | to the end %d, inside every limit %d'%(len(H)+R,R,len(H),ask.sum(),st.sum(),H[st,80].max(),1e3*H[st,81].max(),land.sum(),(H[:,10]==0).sum(),sum(o[10]==0 and not judge(o)[1] for o in H)))
print('   onto the landing: seed, way from the question to the end of the climb:',', '.join('%d %.2f m'%(o[112],o[81]) for o in H[land]))
for o,x in zip(H,w):
    if o[10]!=0 or judge(o)[1]: print('     seed %d, friction %.2f: %s'%(o[112],o[113],x if o[10]!=0 else 'to the end, outside: '+', '.join(judge(o)[1])))
k=sum(x=='HARD stop' for x in w)+int((H[:,69]>0).sum())+int(np.isin(H[:,10],(1,2,4,9,13)).sum()); m('C3 C4 40 begun, 0 falls, 0 HARD stops, nobody rolled back',k,len(H)==40 and k==0)
k=ask&~land&~(st&(H[:,80]<=8.)&(H[:,81]<=.37)); m('C3 C4 whoever is asked stands within 8 s and .37 m, or is on the landing',[(int(o[112]),round(o[80],1),round(o[81],2)) for o in H[k]] or 'all',not k.any())
k=int((H[:,10]==0).sum()); m('C3 C4 goes on afterwards, to the end at least 39',k,k>=39)
NV=lambda o: 'never' in judge(o)[1] or o[93]>600. or o[94]>570. or o[39]>820. or o[41]>2180.                 # what must not be passed even once: short blows, along the arm at its root, a wheel on an edge, on a flat tread
k=sum(bool(judge(o)[1]) for o in H); m('C3 C4 outside a repeated limit at most 2',k,k<=2); k=[int(o[112]) for o in H if NV(o)]; m('C3 C4 above a line "never" 0 (short blows, along an arm 600/570 N, edge 820 N, tread 2180 N)',k or 0,not k)
if len({int(x) for x in A[:,112]})!=len(A): print('a seed was used twice'); miss+=1
print('ALL MARKS MET' if miss==0 else '%d MISSED'%miss); sys.exit(miss>0)
