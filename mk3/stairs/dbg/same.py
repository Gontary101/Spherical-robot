"""fast.tread_step against sim/model.py's Tread.step(): the same torques, the same start, both ways of stepping; largest difference of the state. same.py [lean deg]"""
import sys,os,math
sys.path.insert(0,os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import numpy as np, mujoco, fast as F
lean=float(sys.argv[1]) if len(sys.argv)>1 else 0.
R=[]
for way in (0,1):
    s=F.Sim(.1286,.32,3); s.set(37.,x=.55,yaw=.05); m,d=s.m,s.d; t=F.tread_args(s.r); t[15][:]=-m.geom_solref[s.r.tread.g][:,0]/F.M.TYRE['K']
    if lean: a=math.radians(lean)/2; q=np.array([math.cos(a),math.sin(a),0,0]); o=np.zeros(4); mujoco.mju_mulQuat(o,q,d.qpos[3:7].copy()); d.qpos[3:7]=o; d.qpos[2]+=.12
    mujoco.mj_forward(m,d); el,ex=np.zeros(2),np.zeros(2); rng=np.random.default_rng(1); u=np.zeros(4); H=[]
    for k in range(1500):
        if k%50==0: u=np.array([8,8,20,20])*rng.uniform(-.3,1,4)
        d.ctrl[:4]=u
        if way: F.tread_step(m._address,d._address,t,el,ex)
        else: s.r.tread.step()
        H.append(np.r_[d.qpos,d.qvel])
    R.append(np.array(H))
e=abs(R[0]-R[1]); print('lean at start',lean,'largest difference of qpos, qvel over 3 s:',e.max(),'path',np.ptp(R[0][:,0]),np.ptp(R[0][:,2]))
