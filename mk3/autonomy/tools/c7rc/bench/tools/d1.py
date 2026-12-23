"""single cases of drop1.py: d1.py 'h,v,seen,seed' ..."""
import sys; a=[tuple(map(float,x.split(','))) for x in sys.argv[1:]]; exec(open('drop1.py').read().split("if __name__")[0])
for h,v,s,k in a: r=job((h,v,int(s),int(k))); print(B.M.tread_name(),'%.0f mm v %.1f %s #%d: fell %d lean max %.1f, wheel %.0f tips %.0f %.0f side %.0f, speed at the edge %.2f, up after %.1f s, body %.1f mm, leaning wheel %s'%(h*1e3,v,'map' if s else 'blind',k,r[3],r[4],*r[7],r[5],r[9],r[10],np.round(r[8]["tilt"])),flush=True)
