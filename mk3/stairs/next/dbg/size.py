"what the entry of StairClimber can know of the size of the stairs: only riser 1 and 2 from the map, with the map's errors as simulated in the proof (test_stairs.climb, roll.rollout). How many right and wrong stairs would a guard refuse?"
import numpy as np
g=np.random.default_rng(1); N=400000
def draw(rise,tread):
    j=lambda: g.uniform(-.005,.005,N); kx=1+g.uniform(-.03,.03,N); X1,X2,H1,H2=1+j(),1+tread+j(),rise+j(),2*rise+j(); x0=1-g.uniform(.8,1.,N); n=lambda s: g.normal(0,s,N)
    b=n(.013); x1=x0+(X1-x0)*kx+n(.011); x2=x0+(X2-x0)*kx+n(.021); h1=H1+b; h2=H2+b+n(.005); return x2-x1,h2-h1,h2/2,h1
for name,s in (('128.6 x 320 (town)',(.1286,.32)),('150 x 300',(.15,.3)),('170 x 290',(.17,.29))):
    t,r,m,h1=draw(*s); print('%-20s measured tread %.0f +- %.0f mm, rise of step 2 %.0f +- %.1f, half of two rises %.0f +- %.1f'%(name,t.mean()*1e3,t.std()*1e3,r.mean()*1e3,r.std()*1e3,m.mean()*1e3,m.std()*1e3))
    a=abs(r-.1286)<.006; b=abs(t-.32)<.006; print('   guard +-6 mm lets through: by rise %.1f %%, by tread %.1f %%, by both %.1f %%'%(100*a.mean(),100*b.mean(),100*(a&b).mean()), '| guard on rise only, up to 139 mm: %.1f %%, up to 145: %.1f %%, up to 148: %.1f %%'%tuple(100*(r<q).mean() for q in (.139,.145,.148)))
