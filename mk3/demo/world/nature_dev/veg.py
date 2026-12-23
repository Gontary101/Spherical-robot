"""For every fixed or moving shot of the film: which part of the picture holds plants that move by more than a third of a pixel, and their shadows; how far they move"""
import sys,math,json,numpy as np, cv2
src=open('vis.py').read().split("for s in F['shots']:")[0]; exec(src)
D=np.load('shoots.npz'); W,H=400,225
el,az=math.radians(L.SUN['el']),math.radians(L.SUN['az']); sun=np.array([math.cos(el)*math.cos(az),math.cos(el)*math.sin(az),math.sin(el)])
tot=0
for s in F['shots']:
    if s['id'] not in rob: continue
    a,b=rob[s['id']]; b=b if s['id'] not in('ball','unfold') else a; c=s['camera']; A=[]; Sh=[]; M=[]
    for u in (.1,.5,.9):
        x=a+(b-a)*u; r=np.array([x,ry(x) if s['id'] not in('ball','unfold') else -.6,(1.02 if x>9.5 else .12 if x>3 else 0)+.33])
        if 'orbit' in c:
            v=lambda q: np.interp(u,[k[0] for k in q['k']],[k[1] for k in q['k']]) if isinstance(q,dict) else q
            o=c['orbit']; z1,e1,d=math.radians(v(o['az'])),math.radians(v(o['el'])),v(o['dist']); pos=r+d*np.array([math.cos(e1)*math.cos(z1),math.cos(e1)*math.sin(z1),math.sin(e1)])
        else: pos=np.array(c['pos'],float)
        z=pos-r; z/=np.linalg.norm(z); X=np.cross([0,0,1.],z); X/=np.linalg.norm(X); Y=np.cross(z,X); f=c['lens']/36*W
        im=np.zeros((H,W),np.uint8); sh=im.copy(); amp=[]
        for n in D.files:
            if n.endswith('|sd'): continue
            P=D[n]; sd=D[n+'|sd']; big=.16 if n.startswith('tree') else .30 if n.startswith('park') else .05
            fl=.006 if n.startswith(('tree','plant','ivy')) else .008                       # flutter of the leaves about their stalks, m
            def proj(Q):
                q=Q-pos; dd=-q@z; ok=dd>.5; px=np.stack([q@X/np.maximum(dd,.5)*f+W/2,H/2-q@Y/np.maximum(dd,.5)*f],1); ok&=(px>-20).all(1)&(px<(W+20,H+20)).all(1); return px,dd,ok
            px,dd,ok=proj(P)
            for (u_,v_),q in zip(px[ok],dd[ok]): cv2.circle(im,(int(u_),int(v_)),max(1,int(round(big*f/q))),1,-1)
            if ok.any(): amp.append(((sd[ok]+fl)*2.8*f*1600/W/dd[ok]))
            if n.startswith('tree') or n.startswith('park'):                       # shadows on the ground (or on the house front x = 20)
                g=np.where(P[:,0]>9.5,1.02,.12); k=(P[:,2]-g)/sun[2]; k=np.minimum(k,np.where(P[:,0]<20,(20-P[:,0])/-sun[0],9e9)); Q=P-sun*k[:,None]; Q[:,2]=np.maximum(Q[:,2],0)
                px,dd,ok=proj(Q)
                for (u_,v_),q in zip(px[ok],dd[ok]): cv2.ellipse(sh,(int(u_),int(v_)),(max(1,int(round(big*1.4*f/q))),max(1,int(round(big*1.4*f/q*.4)))),0,0,360,1,-1)
        A.append(im.mean()); Sh.append(((sh>0)&(im==0)).mean()); M.append(np.concatenate(amp) if amp else np.zeros(1))
    m=np.concatenate(M); print('%-7s %4.1f s  %-6s plants %2.0f %%, shadows %2.0f %% of the picture; peak to peak px (1600 wide) median %.1f, 95 %% %.1f'%(s['id'],s['dur'],'orbit' if 'orbit' in c else 'fixed',100*np.mean(A),100*np.mean(Sh),np.median(m),np.percentile(m,95)))
