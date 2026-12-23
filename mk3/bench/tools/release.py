"""The counted runs of a release on seeds nobody tuned with: release.py PROCS 'groups' first_seed out.json [runs per case]
"arrived": did what it was told; "inside": also no limit of the parts exceeded. All with noisy, late sensors, mast up.
groups: floor slabs edges (30 mm) edges50 kerbs bridge falls stops turns slopes still"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
import json, multiprocessing as mp
D=np.degrees; H=[]; o=B.Log.__init__
def init(self,rows,r,ll): o(self,rows,r,ll); H.append(self)
B.Log.__init__=init; B.SEEN=True
# N: main wheel upright, front tip, rear tip, a tip sideways, across an arm in its plane (all below 15 Hz), main wheel on an edge; each repeated, once.
# Short blows on a tip (below 100 Hz, bench/lowlevel.py: BLOW): again: above what the arm takes again and again, once in a run at most; never: 1 = the limit
LIM=dict(flat=B.FLAT,front=(383.,515.),rear=(383.,383.),side=(90.,90.),across=(300.,300.),edge=B.EDGE,again=(1,1),never=(1.,1.))
def cases(G,s0,n):
    J=[]
    for s in range(s0,s0+(n or 24)):
        if 'slabs' in G: J.append(('slabs 20 mm at 1.0 m/s','street',(s,'slabs20',1.0),dict(noise=True,least=0.)))
    for name,hs,m in (('edges',(30,),12),('edges50',(50,),6),('kerbs',(100,150),6)):
        if name in G:
            for h in hs:
                for u in (True,False):
                    for s in range(s0,s0+(n or m)):
                        g=np.random.default_rng(70+s); e=(-20,20)[s%2]
                        J.append(('%s %s %d mm, map of the town, 20 mm off'%('edge' if h<100 else 'kerb','up' if u else 'down',h),'kerb',(h/1e3,u),dict(turn=float(g.uniform(-5,5)),mu=float(g.uniform(.6,.95)),seed=s,noise=True,T=30)))
    if 'bridge' in G:
        for i in range(n or 12):
            s=s0+i; g=np.random.default_rng(70+s); y=(0,20,-20,float(g.uniform(-15,15)))[i%4]
            J.append(('cable bridge, map of the town, 20 mm off'+(', 4 kg' if i//2%2 else ''),'bridge',(y,(.3,.4,.5)[i%3]),dict(mu=float(g.uniform(.6,.95)),seed=s,noise=True,**(dict(cargo='drawers') if i//2%2 else {}))))
    for s in range(s0,s0+(n or 20)):
        if 'falls' in G:
            q=dict(drop=s,mu=(.9,.6,.4)[s%3],noise=True,seed=s); p=[(16,0,0,False,'unfold')]
            J+=[('fall from 0.22 m, any attitude','modes',(p,),q),('fall from 0.20 m with 4 kg, any attitude','modes',(p,),dict(q,cargo='drawers'))]
    if 'floor' in G:
        for s in range(s0,s0+(n or 4)):
            for d in (0,5,8):
                for v in (1.,2.): J.append(('%s, %s, asked %.1f m/s'%('smooth floor' if not d else 'smooth slope of %d deg, up and down'%d,'known to be smooth' if v>1 else 'own map',v),'cruise',(d,v),dict(yaw=(0.,B.math.pi)[s//2%2] if d else 0.,noise=True,seed=s,smooth=2. if v>1 else 0.)))
    for s in range(s0,s0+(n or 6)):
        if 'stops' in G:
            for v in (.5,1,2):
                for mu in (.9,.5): u=.85*mu; J.append(('stop from %.1f m/s, mu %.1f'%(v,mu)+(', known floor' if v>.5 else ', own map'),'stop',(v,1.35*v*v/(2*9.81*u/(1+.6*u))+.12*v+.03),dict(mu=mu,noise=True,seed=s,smooth=2. if v>.5 else 0.)))
            if s<s0+2: J.append(('stop from 5 m/s, mu 0.9 (known floor; what it can, not what it may)','stop',(5,2.9),dict(mu=.9,noise=True,seed=s,smooth=9.,hmap=B.LL.FLAT)))
        if 'turns' in G:
            for v,w in ((0,1),(0,2),(.5,1),(.5,2),(1.,1.5),(1.5,1)):
                for mu in (.9,.5): J.append(('turn %.1f rad/s at %.1f m/s'%(w,v),'spin',(v,w,.8*w),dict(mu=mu,noise=True,seed=s,smooth=2. if v>.5 else 0.)))
        if 'pushes' in G:
            for v in (0.,.5,1.):
                for F,side,w in ((50,False,'from behind'),(-50,False,'from the front'),(50,True,'sideways')): J.append(('pushed with 50 N for 0.5 s %s, %s'%(w,'standing' if not v else 'at %.1f m/s'%v),'shove',(F,side,v),dict(mu=(.9,.6)[s%2],noise=True,seed=s,smooth=2. if v>.5 else 0.)))
        if 'slopes' in G:
            for d in (5,8): J.append(('turn on the spot on %d deg'%d,'slope',(d,.8,20),dict(noise=True,seed=s)))
            for d,y in ((12,0),(12,180),(20,0),(5,90)): J.append(('stand on %d deg, %s'%(d,{0:'front uphill',180:'front downhill',90:'across'}[y]),'slope',(d,0.,20),dict(yaw=B.rad(y),noise=True,seed=s)))
            for d in (12,20): J.append(('climb %d deg and stop'%d,'grade',(d,.5),dict(mu=.8,noise=True,seed=s)))
    if 'still' in G:
        for i in range(n or 20):
            w,(jn,j)=('flat','slope','edge')[i%3],(('0.05 m',(.05,0.)),('0.3 m',(.3,0.)),('1 m',(1.,0.)),('5 deg',(0.,B.rad(5))))[i%4]
            J.append(('stand still 20 s, %s'%{'flat':'flat','slope':'5 deg','edge':'set down on an edge of 20 mm'}[w],'still',(w,j,s0+i),dict(mu=(.9,.6)[i%2])))
    return J
def job(x):
    name,f,p,k=x; H.clear(); r=getattr(B,f)('release',name,*p,**k); L=H[-1]; F,w,q=r['loads'],r['wheel'],L.blows()
    return dict(case=name,seed=k.get('seed',p[0] if f=='street' else p[2] if f=='still' else 0),ok=r['ok'],value=r['value'],flat=w['flat'][0],flat15=F[0],front=F[1],rear=F[2],side=F[3],edge=w['edge'][0],over=w['edge_n'][0],km=w['km'],body=r['pen_mm'][2],meet=r['meet_mm'],tyre=r['pen_mm'][0],tip=r['tip'][3],pitch=float(D(np.abs(L['pitch']).max())),lean=float(D(np.abs(L['roll']).max())),num=r['num'],ms=[r['ms'],r['ms99']],
        across=q['lasting'],again=q['again'],never=q['never'],blow=q,arm=L.arm(100),arm15=L.arm(15),
        safe=not r['ok'] and not B.fell(L)[1],fall=f=='modes')
# (in a fall the wheels and the shell take the ground)
# (an edge nobody could see may pass 600 N, once in a run: that uses up the one time a run has)
def worst(r,once=False): return [k for k in LIM if not (r['fall'] and k in ('flat','edge','again')) and r[k]>LIM[k][int(once or k=='edge' and r['over']+r['again']<2)]]
if __name__=='__main__':
    G,s0,n=a[2].split('+'),int(a[3]),int(a[5]) if len(a)>5 else 0
    with mp.Pool(int(a[1]),maxtasksperchild=8) as P: R=[(r,open(a[4]+'l','a').write(json.dumps(r,default=float)+'\n'))[0] for r in P.imap(job,cases(G,s0,n),chunksize=1)]      # (line by line as well: a machine can vanish)
    json.dump(dict(tyre=B.M.tread_name(),mast=B.MAST,first_seed=s0,limits=LIM,runs=R),open(a[4],'w'),default=float)
    print(B.M.tread_name(),'| seeds from',s0,'| mast',B.MAST)
    print('%-46s %8s %7s %7s | %5s %5s %5s %5s %5s %5s | %6s %6s %5s %5s | %5s %5s %4s'%('case','arrived','inside','safe','front','rear','side','edge','flat','body','side*','acr.*','again','never','pitch','lean','>600'))
    for c in dict.fromkeys(r['case'] for r in R):
        Q=[r for r in R if r['case']==c]; m=lambda k: max(r[k] for r in Q)
        print('%-46s %3d / %2d %3d /%2d %7s | %5.0f %5.0f %5.0f %5.0f %5.0f %5.1f | %6.0f %6.0f %5d %5.2f | %5.1f %5.1f %4d'%(c,sum(r['ok'] for r in Q),len(Q),sum(r['ok'] and not worst(r) and not r['meet'] and (r['body']==0 or r['fall']) for r in Q),len(Q),sum(r['safe'] for r in Q) or '-',m('front'),m('rear'),m('side'),m('edge'),m('flat'),m('body'),max(r['blow']['N'][0] for r in Q),max(r['blow']['N'][1] for r in Q),sum(r['again'] for r in Q),m('never'),m('pitch'),m('lean'),sum(r['over'] for r in Q)))
    for r in R:
        w=worst(r)+(['body'] if r['body']>0 and not r['fall'] else [])+(['ARMS TOUCH %.1f mm'%r['meet']] if r['meet'] else [])
        if w or not r['ok']: print('  %s: %s #%d %s | front %d rear %d side %d edge %d flat %d N body %.1f mm | 100 Hz side %d across %d N, again %d never %.2f'%('over '+' '.join(w)+('' if not worst(r,True) else ' (also above what it may take once)') if w else 'not',r['case'],r['seed'],r['value'],r['front'],r['rear'],r['side'],r['edge'],r['flat'],r['body'],*r['blow']['N'],r['again'],r['never']))
    for r in R:
        if r['fall'] and r['again']: print('  look at the trunnion\'s bearing: %s #%d, 100 Hz side %d across %d N, %d blows'%(r['case'],r['seed'],*r['blow']['N'],r['again']))
    print('step time mean %.2f ms, 99 %% %.2f ms'%(np.mean([r['ms'][0] for r in R]),max(r['ms'][1] for r in R)))
