# not proven, work in progress: state of 23 Dec 09:00 UTC, see ../../handoff/stairs.md; the released files are one folder up
import sys,numpy as np
for a in sys.argv[1:]:
    f,s0=a.split(':'); o=np.load(f)
    for i,r in enumerate(o):
        if max(r[60],r[35])>1.0e-4: print('%s %d: over %.2f/%.2f mm at %.2f s, wheel %d (0,1 front), load %.0f N, overlap %.1f mm, landed at %.2f m/s %.3f s before, step*10+mode %d, by landing %.2f, on nosing %d'%(f.split('/')[-1],int(s0)+i,r[60]*1e3,r[35]*1e3,r[43],r[44],r[45],r[46],r[47],r[48],r[49],r[50],r[51]))
