"""peaks per height and direction from a folder of cases or a bench text: tab.py file"""
import re,sys,collections; sys.path[:0]=['../..','../../sim']; from sim.model import EDGE_LIMIT; EL=EDGE_LIMIT[0]
G=collections.defaultdict(list)
for l in open(sys.argv[1]):
    m=re.match(r'(\w+)\s+kerb (up|down) (\d+) mm at (\d+)° \+-5° #(\d+)\s+(.*)',l)
    if not m: continue
    v,u,h,a,k,t=m.groups(); f=re.search(r'depth ([\d.]+)/([\d.]+)/([\d.]+), rest ([\d.]+).*?landing \+([\d.]+).*?load (\d+)/(\d+)/(\d+)/(\d+) N.*?, (\d+) N on an edge',t)
    x=[float(z) for z in f.groups()]; vm=re.search(r'fastest ([\d.]+)',t); la=re.search(r'landed at ([\d.]+)',t)
    G[u,int(h)].append((v,int(a),int(k),*x,float(vm[1]),float(la[1])))
print(f'dir  h    n climbed pass | edge max (case) >{EL:.0f} (540 until 22 Dec 14 h UTC) | wheel front rear side | tyre body rest tipexc | vmax land')
for (u,h),R in sorted(G.items(),key=lambda z:(z[0][0]!='up',z[0][1])):
    e=max(R,key=lambda r:r[12]); mx=lambda i:max(r[i] for r in R)
    print(f"{u:4s} {h:3d} {len(R):3d} {sum(r[0]!='FAIL' for r in R):3d} {sum(r[0]=='pass' for r in R):3d} | {e[12]:4.0f} ({e[1]}°#{e[2]}) {sum(r[12]>EL for r in R):2d} | {mx(8):4.0f} {mx(9):4.0f} {mx(10):4.0f} {mx(11):3.0f} | {mx(3):4.1f} {mx(5):3.1f} {mx(6):3.1f} {mx(7):.2f} | {mx(13):.2f} {mx(14):.2f}  fails {[f'{r[1]}#{r[2]}' for r in R if r[0]=='FAIL']}")
