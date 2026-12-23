# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
"""stay.py table seed0 n seconds: a climb is stopped on purpose on a tread (no camera from step 3 on); does the robot stay there? seconds < 0: with all motors off, only friction and the clutch of the front tip"""
import sys,os; os.environ['STAY']=sys.argv[4]; os.environ['BLIND']=os.environ.get('BLIND','3'); sys.path.insert(0,sys.path[0]+'/..')
from roll import *
P=np.load(sys.argv[1]); s0,n=int(sys.argv[2]),int(sys.argv[3]); good=seen=0
for q in range(s0,s0+n):
    f=Flight(.1286,.32,n=7,jitter=.005,seed=q); f.sample(np.random.default_rng(q),1.); o,_=f.run(P,T=200.); p=f.par
    print('%d on tread %d, %.0f s %s: %s | moved %.0f mm along, %.0f mm down | body %.1f mm, lean %.0f, pitch at the end %.0f deg, highest since the start %.0f | cargo %.0f, friction %.2f | torque rms %s N m'%(q,o[0],o[1],'power off' if float(sys.argv[4])<0 else 'held',WHY[int(o[10])] or '-',o[70]*1e3,o[71]*1e3,o[17]*1e3,math.degrees(o[4]),math.degrees(math.atan2(2*(f.d.qpos[4]*f.d.qpos[6]-f.d.qpos[3]*f.d.qpos[5]),1-2*(f.d.qpos[4]**2+f.d.qpos[5]**2))),math.degrees(o[2]),p['load'],p['mu'],o[5:9].round(1)),flush=True)
    seen+=int(o[10])!=12; good+=int(o[10])==10 and o[0]==int(os.environ['BLIND'])-1 and o[70]<.05 and o[17]<=0
print('COUNT stopped on the tread before the step it cannot see, and stayed there: %d of %d (refused at the bottom %d)'%(good,seen,n-seen))
