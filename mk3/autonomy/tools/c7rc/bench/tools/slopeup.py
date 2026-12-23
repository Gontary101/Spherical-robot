"""gets up on a slope: slopeup.py '(5,8,12)' '(0,45,90)'   (deg, heading against the slope) folded and lying on both tyres, told to stand"""
import sys; a=sys.argv; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
for g in eval(a[1]):
    for y in eval(a[2]):
        xml,h=B.WD.slope(g); r=B.M.Robot(B.M.build_xml(xml,mu=.9)); B.WD.place(r,h,0,0,math.radians(y),standing=False); ll=B.LL.LowLevel(); q=r.state(); ll.wbc.reset(); ll._enter('getup',q); x0=q['pos'][:2].copy(); t0=None; seq=['getup']; vm=0
        for i in range(int(12/B.DT)):
            q=r.state(); r.apply(ll.step(q,0,0,B.DT,h,request='unfold' if i==0 else None)); r.step(); vm=max(vm,abs(q['v']))
            if ll.mode!=seq[-1]: seq.append(ll.mode)
            if ll.mode=='drive' and t0 is None: t0=q['t']
        d=q['pos'][:2]-x0; print('%2.0f° heading %2.0f°: %s, stands after %s s, moved %.2f m, fastest %.2f m/s, now %.2f m/s, lean %.0f°'%(g,y,' > '.join(seq),t0 and round(t0,1),math.hypot(*d),vm,q['v'],math.degrees(q['lean'])),flush=True)
