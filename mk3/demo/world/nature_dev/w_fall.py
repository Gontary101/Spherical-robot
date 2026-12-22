import wind as WI
G.planters(C)
q=time.time(); G.park(C); print('park',round(time.time()-q,1))
WI.FILE='/home/user/Spherical-robot/mk3/demo/world/nature_dev/fall.npz'
q=time.time(); WI.build(C); print('wind.build',round(time.time()-q,1))
q=time.time(); u=time.process_time(); s.frame_set(5); a=WI.pose(s,10.0); print('pose',round(time.time()-q,2),'wall',round(time.process_time()-u,2),'cpu; in the air',len(a))
fl=[o for o in s.objects if 'fly' in o]; print('fly',len(fl))
print('in the air per second',[sum(1 for o in fl if WI._track(o,t)[2]) for t in range(0,66,3)])
