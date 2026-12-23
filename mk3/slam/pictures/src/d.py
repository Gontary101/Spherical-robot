import numpy as np
from PIL import Image, ImageDraw, ImageFilter
from ren import *
# thumbnails: what a piece looks like to the robot
q=np.load("pieces.npz"); S=6
def pic(sets,turn=None):
    im=Image.new("RGB",(96*S,96*S),(20,26,33)); d=ImageDraw.Draw(im)
    for c,col,k in sets:
        for x,y in c: d.rectangle([(x+12)/.25*S-S*k/2,(12-y)/.25*S-S*k/2,(x+12)/.25*S+S*k/2,(12-y)/.25*S+S*k/2],fill=col)
    return im
B,O,Fr=(80,165,240),(240,135,55),(38,48,58)
pic([(q["p_cf"],Fr,1),(q["p_cu"],B,1.05)]).save("p1.png"); pic([(q["q_cf"],Fr,1),(q["q_cu"],O,1.05)]).save("p2.png")
M=q["M"]; u=q["q_cu"]@M[:2,:2].T+M[:2,3]; pic([(q["p_cf"],Fr,1),(q["p_cu"],B,1.05),(u,(250,250,250),.6)]).save("p3.png")
# oblique map with way, live scan, robot
p=z["own"]; h=np.load("h.npy"); i=z["i"]; a=np.load("keep/out/t111n111_Lown.npz"); T=a["T"][:,:3,3]
from importlib import import_module
def ramp(h):
    c=np.array([[62,78,92],[70,100,118],[84,150,166],[150,205,206],[236,248,240]],np.float32); t=np.interp(h,[0,.08,.6,2.2,6],range(5)); j=np.minimum(t.astype(int),3); return c[j]+(c[j+1]-c[j])*(t-j)[:,None]
k=(p[:,1]>-10)&(p[:,1]<75); c=ramp(h); eye,at,f,W,H=(36,-27,38),(-8,31,0),1640,2560,1440; now=705

def pr(x,up=0): return np.stack(cam(np.atleast_2d(x)+[0,0,up],eye,at,f*W/1920,W,H)[:2],1)
f0=f*W/1920
I,Zb=splat(*cam(p[k],eye,at,f0,W,H),c[k],W,H,(13,17,22),2)
I=edl(I,Zb,1.2)
im=Image.fromarray(I.clip(0,255).astype(np.uint8)); x,y,s=cam(p[i==now],eye,at,f0,W,H)
ov=Image.new("RGBA",(W*2,H*2),(0,0,0,0)); d=ImageDraw.Draw(ov); way=[tuple(v*2) for v in pr(T,-.05)]
d.line(way,fill=(240,110,40,255),width=11,joint="curve")
for v in pr(T[0]): d.ellipse([v[0]*2-26,v[1]*2-26,v[0]*2+26,v[1]*2+26],fill=(255,255,255,255),outline=(240,110,40,255),width=11)
im=im.convert("RGBA"); im.alpha_composite(ov.resize((W,H),Image.LANCZOS)); im.convert("RGB").save("map.png")
for n,v in dict(atelier=(0,0,0),cour=(18,18,0),parc=(20,48,0),rue=(-45,40,0),terrasse=(-22,40,0),robot=T[now],arcade=(-14,16.5,3)).items(): print(n,(pr(v)[0]/[W,H]*100).round(1))
