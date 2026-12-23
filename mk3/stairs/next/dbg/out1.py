# not proven (23 Dec: 495 of 500 simulated climbs to the top, 1 fall), frozen: see ../../handoff/stairs.md; the older files one folder up have the wrong centre of mass, do not use them
import sys,numpy as np
sys.path.insert(0,sys.path[0]+'/..')
KIND=['side','root side','plane','inner wheel']
for a in sys.argv[1:]:
    f,s0=a.split(':'); o=np.load(f); s0=int(s0)
    for i,r in enumerate(o):
        if r[93]>600 or r[94]>570 or r[95]>1 or r[104]>1 or r[10]!=0 and r[10]!=8 or r[41]>1000:
            print('%d why %d steps %d back %d | root 100Hz %.0f/%.0f, tip 15Hz worst at %.2f s step.mode %d x-X %.3f arm %d | tread %.0f edge %.0f | never %.2f at %.2f s %d arm %d %s, blows %d'%(s0+i,r[10],r[0],r[11],r[93],r[94],r[72],r[73],r[74],r[75],r[41],r[39],r[95],r[106],r[107],r[108],KIND[int(r[109])],r[104]))
    print(f,'ways back: climbs with',sum(o[:,11]>0),'of',len(o),'total',o[:,11].sum())
