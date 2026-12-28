"""Mesures par bandes, sans sous-échantillonnage, D65 sRGB et CIEDE2000."""
from pathlib import Path
from combine import need, read
HERE = Path(__file__).resolve().parent
import numpy as np, cv2
cv2.setNumThreads(1)
limits=read(HERE/'limits.json')
def lab(a):
    s=a.astype('float64')/255
    s=np.where(s<=.04045,s/12.92,((s+.055)/1.055)**2.4)
    xyz=s@np.array([[.4124564,.3575761,.1804375],[.2126729,.7151522,.072175],
                    [.0193339,.119192,.9503041]]).T/[.95047,1,1.08883]
    c=6/29
    x,y,z=np.where(xyz>c**3,np.cbrt(xyz),xyz/(3*c*c)+4/29).transpose(2,0,1)
    return 116*y-16,500*(x-y),200*(y-z)
def delta(p,q):
    l1,a1,b1=p
    l2,a2,b2=q
    c=(np.hypot(a1,b1)+np.hypot(a2,b2))*.5
    def r(c):
        k=(c/25)**7
        return np.sqrt(k/(1+k))
    g=1+.5*(1-r(c))
    a1,a2=g*a1,g*a2
    c1,c2=np.hypot(a1,b1),np.hypot(a2,b2)
    h1=np.arctan2(b1,a1)%(2*np.pi)
    h2=np.arctan2(b2,a2)%(2*np.pi)
    ach=c1*c2==0
    dh=h2-h1
    d=np.where(ach,0,np.where(abs(dh)<=np.pi,dh,dh-np.copysign(2*np.pi,dh)))
    h=np.where(ach,h1+h2,np.where(abs(dh)<=np.pi,(h1+h2)/2,((h1+h2)/2+np.pi)%(2*np.pi)))
    c=(c1+c2)/2
    t=1-.17*np.cos(h-np.pi/6)+.24*np.cos(2*h)+.32*np.cos(3*h+np.pi/30)-.20*np.cos(4*h-np.deg2rad(63))
    z=((l1+l2)/2-50)**2
    dl=(l2-l1)/(1+.015*z/np.sqrt(20+z))
    dc=(c2-c1)/(1+.045*c)
    du=2*np.sqrt(c1*c2)*np.sin(.5*d)/(1+.015*c*t)
    rt=-2*r(c)*np.sin(np.pi/3*np.exp(-((np.rad2deg(h)-275)/25)**2))
    return np.sqrt(dl*dl+dc*dc+du*du+rt*dc*du)
def test_formula():
    p=np.array([[50,2.6772,-79.7751],[50,3.1571,-77.2803],[50,2.8361,-74.0200],
                [50,0,0],[50,2.49,-.001],[50,-.001,2.49],[50,2.5,0]]).T
    q=np.array([[50,0,-82.7485]]*3+[[50,-1,2],[50,-2.49,.0011],[50,.0011,-2.49],[73,25,-18]]).T
    target=[2.0425,2.8615,3.4412,2.3669,7.2195,4.7461,27.1492]
    for v in (delta(p,q),delta(q,p)):
        need(np.allclose(v,target,atol=.00005,rtol=0),repr(v))
    need(np.allclose(lab(np.array([[[255,0,0]]],np.uint8)),np.array([53.2408,80.0925,67.2032])[:,None,None],atol=.0001),'sRGB red')
def y(rgb):
    return cv2.transform(rgb.astype(np.float32),np.array([[.2126,.7152,.0722]],np.float32))
def ssim(x,y):
    # Gaussian SSIM, K1=.01 K2=.03, 255 range. Reflect border, population moments.
    x=x.astype(np.float64)
    y=y.astype(np.float64)
    def g(a):return cv2.GaussianBlur(a,(11,11),1.5,borderType=cv2.BORDER_REFLECT_101)
    m,n=g(x),g(y)
    vx,vy,xy=g(x*x)-m*m,g(y*y)-n*n,g(x*y)-m*n
    a,b=2.55**2,7.65**2
    return ((2*m*n+a)/(m*m+n*n+a))*((2*xy+b)/(vx+vy+b))
def metrics(a,b,previous):
    need(a.shape==b.shape==(1080,1920,3) and a.dtype==b.dtype==np.uint8,'grade shape')
    x,z=y(a),y(b)
    err=z-x
    de=np.empty(x.shape,np.float32)
    sm=np.empty_like(de)
    for i in range(0,len(a),48):
        rows=slice(i,i+48)
        de[rows]=delta(lab(a[rows]),lab(b[rows]))
        start=max(0,i-5)
        stop=min(len(a),i+53)
        sm[rows]=ssim(x[start:stop],z[start:stop])[i-start:i-start+48]
    result={}
    for name,(u,v,right,bot) in limits['zones'].items():
        rect=np.s_[v:bot,u:right]
        local=de[rect]
        d=dict(ssim=float(sm[rect].mean(dtype=np.float64)),de00_mean=float(local.mean(dtype=np.float64)),
               de00_p95=float(np.percentile(local,95)),de00_p99=float(np.percentile(local,99)))
        if previous is not None:
            e=err[rect]-previous[rect]
            d.update(temporal_rms=float(np.sqrt((e*e).mean(dtype=np.float64))),
                     temporal_p99=float(np.percentile(abs(e),99)))
        need(all(np.isfinite(list(d.values()))),'non-finite scores')
        d['fail']=[k for k,val in d.items() if
                   (val<limits[k+'_min'] if k=='ssim' else val>limits[k+'_max'])]
        result[name]=d
    return result,err
