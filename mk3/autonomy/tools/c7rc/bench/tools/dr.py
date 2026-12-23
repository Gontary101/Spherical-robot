import sys; exec(open('un.py').read().split('def main')[0].split('"""',2)[2])
n=sys.argv[1]; H=[]; oi=B.LL.LowLevel.__init__
o=B.Log.__init__
def init(self,rows,r,ll): o(self,rows,r,ll); H.append(self)
B.Log.__init__=init
B.show=lambda r: print(r['value'])
for j in B.jobs('modes',None,0,None):
    if n in j[1][1]:
        B.one(j); L=H[0]; g=L['gap']; t=L['t']; last=None
        for i in range(0,len(t)):
            low=g[i]<.056 or i%100==0 and t[i]<3
            if low and (last is None or i-last>=int(sys.argv[2])):
                last=i; print('%.3f %s gap %.0f qF %.2f qR %.2f lean? roll %.0f pitch %.0f tauF %.0f tauR %.0f'%(t[i],B.MODES[int(L['mode'][i])],g[i]*1e3,L['qF'][i],L['qR'][i],B.deg(L['roll'][i]),B.deg(L['pitch'][i]),L['tf'][i],L['tb'][i]))
