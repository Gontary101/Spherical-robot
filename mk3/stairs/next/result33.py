# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""result33.py folder: tables of the one proof (proof33.sh), ready for handoff/stairs.md. Every climb begun counts, nothing is left out."""
import sys,os,re,numpy as np; from cl import judge,why,LIM; from byc import mass
D=sys.argv[1]; S=[q for q in ('p1','p2','p3','p4','n','ht','hc','j') if os.path.exists('%s/%s.npy'%(D,q))]; A={q:np.load('%s/%s.npy'%(D,q)) for q in S}
FELL=(1,2,4,9,13); one=lambda o: 'fell' if o[10] in FELL else 'ok' if o[10]==0 and not judge(o)[1] else 'end' if o[10]==0 else 'hard' if why(o)=='HARD stop' else 'rolled' if o[69]>0 else 'gave up' if o[10]==10 else 'other'
def row(nm,X):
    if not len(X): return
    b=[o for o in X if o[10]!=12]; w=[one(o) for o in b]; e=w.count('ok')+w.count('end'); n=len(b); c=lambda k:w.count(k)
    print('| %s | %d | %d | %d | %d (%.1f %%) | %d (%.1f %%) | %d | %d | %d | %d | %d |'%(nm,len(X),len(X)-n,n,e,100*e/max(n,1),c('ok'),100*c('ok')/max(n,1),c('hard'),c('gave up'),c('rolled'),c('fell'),c('other'))); return e,n,c('fell'),b
hd='| set | drawn | refused at the bottom | begun | to the end | inside every limit | HARD stop | gave up safely | rolled back, caught | fell | other |\n|---|---|---|---|---|---|---|---|---|---|---|'
print(hd); [row(q,A[q]) for q in S]; M=[A[q] for q in ('p1','p2','p3','p4','n') if q in A]
if M:
    X=np.concatenate([x[:,:115] for x in M]); e,n,f,_=row('**p1 to p4 and n**',X); print('\nRULE 0 falls, at least 95 %% to the end: %d falls, %d of %d = %.1f %% -> %s'%(f,e,n,100*e/n,'MET' if f==0 and e>=.95*n else 'MISSED'))
    m=np.array([mass(o[112],o[114]) for o in X]); print('\n'+hd.replace('set','total mass (p1 to p4 and n)',1)); [row(k,X[q]) for k,q in (('below 36.5 kg',m<36.5),('36.5 to 38 kg',(m>=36.5)&(m<38)),('above 38 kg',m>=38))]
    print('\n'+hd.replace('set','true friction (p1 to p4 and n)',1)); [row('%.2f to %.2f'%(a,b),X[(X[:,113]>=a)&(X[:,113]<b)]) for a,b in ((.6,.66),(.66,.7),(.7,.75),(.75,.91))]
    ok=X[X[:,10]!=12]; end=ok[ok[:,10]==0]
    print('\nof the %d to the end: s per step median %.1f, most %.1f | nose up most %.0f, down most %.0f, lean most %.1f deg | torque rms of the worst motor median %.0f, most %.0f N m (40) | body deepest %.1f mm in %d climbs | tyre pressed in most %.1f mm at an edge | tip beyond its formula most %.2f mm'%(len(end),np.median(end[:,1]/7),(end[:,1]/7).max(),np.degrees(end[:,2].max()),np.degrees(end[:,3].min()),np.degrees(end[:,4].max()),np.median(end[:,5:9].max(1)),end[:,5:9].max(),end[:,17].max()*1e3,(end[:,17]>0).sum(),end[:,40].max()*1e3,1e3*max(end[:,60].max(),end[:,35].max())))
    print('\nmost load in N, 15 Hz (at the root 100 Hz): climbs to the end (in brackets: all climbs begun)')
    C=dict(front_tip=18,rear_tip=19,along_front=20,along_rear=21,across_front=22,across_rear=23,side_front=24,side_rear=25,wheel_of_front_tip=30,main_wheel_edge=39,main_wheel_tread=41,root_front=93,root_rear=94)
    print('| cargo | climbs | '+' | '.join(k.replace('_',' ') for k in C)+' |\n|'+'---|'*(len(C)+2))
    for k,q in (('0 kg',0),('2 kg',2),('4 kg',4)):
        a,b=end[end[:,114]==q],ok[ok[:,114]==q]
        if len(a): print('| %s | %d | '%(k,len(a))+' | '.join('%.0f (%.0f)'%(a[:,c].max(),b[:,c].max()) for c in C.values())+' |')
print()
for q in S:
    for o in A[q]:
        if o[10]!=12 and one(o)!='ok':
            v,b=judge(o); print('%s %d %s, step %d+%.2f, friction %.2f felt %.2f, %.1f kg, cargo %.0f: %s'%(q,o[112],one(o),o[0],o[12],o[113],o[64],mass(o[112],o[114]),o[114],', '.join('%s %.4g (%.4g)'%(k,v[k],LIM[k][2]) for k in b) or '-'))
