"""tips.py file.npy ... (SAVE= of cl.py): the largest tip loads of a set of climbs and where they occur"""
import sys,numpy as np
O=np.vstack([np.load(f) for f in sys.argv[1:]]); O=O[O[:,10]!=12]
for name,v,k in (('along and across together (15 Hz)',O[:,18:20].max(1),72),('sideways (15 Hz)',O[:,24:26].max(1),76)):
    print(name,'median %.0f N'%np.median(v))
    for i in np.argsort(-v)[:3]: q=O[i,k:k+4]; print('   %.0f N, %s arm, %s, axle %+.0f mm from that nosing, %.1f s | that climb: %s, one wheel %.0f N, raw %.0f N'%(v[i],('front','rear')[int(q[3])],'landing' if q[1]//10>7 else 'step %d %s'%(q[1]//10,('on the tread before it','crossing it')[int(q[1])%10]) if q[1]>=20 or q[1]%10 else 'approach and notch of step 1',q[2]*1e3,q[0],'to the end' if O[i,10]==0 else 'not to the end',O[i,30],O[i,26:28].max()))
