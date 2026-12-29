# playdbg.py mission until t1,t2,.. [full]: runs a mission, pictures of what the robot believes at these times -> dbg/<mission>_<t>.png
import sys,os; sys.path.insert(0,os.environ.get('AUT',os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
import numpy as np, json, play, planner, math
import matplotlib; matplotlib.use('Agg'); import matplotlib.pyplot as plt
mid,until=sys.argv[1],float(sys.argv[2]); TT=[float(x) for x in sys.argv[3].split(',')]; full='full' in sys.argv
os.makedirs('dbg',exist_ok=True); P=play.Play(mid,full,int(os.environ.get('SEED',0)),leg=os.environ['LEG'].split(',') if 'LEG' in os.environ else None, moved={k:[float(z) for z in v.split(',')] for k,v in (q.split(':') for q in os.environ['MOVED'].split())} if 'MOVED' in os.environ else None); step=P.stage.step
FALSE={}
def pic(sim,nav,t):
    T=nav.terrain; m=nav.map; A=nav.field.atlas; p=sim.plane_xy(); W=9.
    fig,ax=plt.subplots(1,2,figsize=(19,9.6)); C=planner.CELL; c,s,tx,ty=nav.p2m
    i,j=np.nonzero(T.known|T.tall); X=m.org[0]+(j+.5)*C; Y=m.org[1]+(i+.5)*C; x=c*X-s*Y+tx; y=s*X+c*Y+ty; k=(abs(x-p[0])<W)&(abs(y-p[1])<W); i,j,x,y=i[k],j[k],x[k],y[k]
    col=np.full((len(i),3),.88); col[T.edge[i,j]>0]=(1,.6,.1); col[T.rough[i,j]>0]=(.6,.3,.8); col[T.tall[i,j]]=(.75,.1,.1); col[T.tall[i,j]&~T.known[i,j]]=(.2,.4,1)
    ax[0].scatter(x,y,s=5,c=col,marker='s',lw=0); ax[0].set_title('t %.1f %s: grey ground, red closed, blue void, orange edge, violet rough'%(t,nav.why.get('why')))
    g=nav.field; a=[(q[0],q[1]) for q in g.path(nav.pos[0],nav.pos[1],nav.yaw,80)]
    if a: a=np.array(a); 
    for b in ax:
        if len(a): b.plot(c*a[:,0]-s*a[:,1]+tx,s*a[:,0]+c*a[:,1]+ty,'g-',lw=2)
        b.plot(*p,'ko'); b.plot([p[0],p[0]+.6*math.cos(sim.s['yaw'])],[p[1],p[1]+.6*math.sin(sim.s['yaw'])],'k-')
        for q,o in zip(P.stage.actors.specs,P.stage.actors.dyn):
            if o['here']: b.plot(*o['p'],'m^')
        b.set_xlim(p[0]-W,p[0]+W); b.set_ylim(p[1]-W,p[1]+W)
    o=A.p['origin']; e=(o[0],o[0]+A.shape[1]*.1,o[1],o[1]+A.shape[0]*.1); G=np.where(np.isfinite(A.G),A.G,np.nan); im=ax[1].imshow(G,origin='lower',extent=e,cmap='viridis',vmin=np.nanmin(G),vmax=np.nanmin(G)+60 if np.isfinite(G).any() else 1)
    sh=np.zeros(A.shape+(4,)); sh[A.p['occ']]=(0,0,0,1); sh[A.shut]=(1,0,0,1); ax[1].imshow(sh,origin='lower',extent=e); ax[1].set_title('atlas: black map, red learned; time to go %.0f s'%A.at(np.array([p[0]]),np.array([p[1]]))[0])
    ax[1].set_xlim(p[0]-W,p[0]+W); ax[1].set_ylim(p[1]-W,p[1]+W)
    plt.savefig('dbg/%s_%03.0f.png'%(mid,t),dpi=55,bbox_inches='tight'); plt.close()
def hook(sim,nav,t):
    step(sim,nav,t)
    if TT and t>=TT[0]: TT.pop(0); pic(sim,nav,t)
    if nav.p2m is not None:                    # people that are not there
        c,s,tx,ty=nav.p2m; real=[o['p'] for o in P.stage.actors.dyn if o['here']]
        for q in nav.people:
            m=np.array([c*q[1]-s*q[2]+tx,s*q[1]+c*q[2]+ty])
            if min([9.]+[np.hypot(*(m-r)) for r in real])>.8: FALSE.setdefault(q[0],[round(t,1),*m.round(1).tolist(),round(float(np.hypot(*(m-sim.plane_xy()))),1),round(float(np.hypot(q[3],q[4])),2),0]); FALSE[q[0]][-1]+=1
P.stage.step=hook
r=P.run(until,rec=None); print(json.dumps({k:v for k,v in r.items() if k not in('log','steps','touches','edge_at_speed')}))
for e in r['touches']+r['edge_at_speed']: print('   TOUCH',e)
print('false people (t, x, y, distance, speed, ticks):',sum(v[-1] for v in FALSE.values())/10,'s',list(FALSE.values()))
json.dump(r,open('dbg/%s.json'%mid,'w'))
