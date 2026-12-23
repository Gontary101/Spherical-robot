"""clip.py dir step out.mp4 : frames -> mp4; step 2/3: only every step-th frame is used, the rest is interpolated along the optical flow; prints the error"""
import sys,glob,subprocess; sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/film')
sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/world'); import layout as L, numpy as np, cv2, finish as FI
d,step,out=sys.argv[1],int(sys.argv[2]),sys.argv[3]; F=sorted(glob.glob(d+'/w*.exr')); I=[FI.exr(f)[0] for f in F]; n=len(I)
g=lambda im,k: (FI.grade(im,k,(im.shape[1],im.shape[0]),L.EXPOSURE,L.LOOK)*255).astype(np.uint8)
lg=lambda a: (np.clip(np.log2(np.maximum(a@np.array([.2126,.7152,.0722]),0)+.01)/10+.7,0,1)*255).astype(np.uint8)
dis=cv2.DISOpticalFlow_create(cv2.DISOPTICAL_FLOW_PRESET_MEDIUM); dis.setFinestScale(0); dis.setPatchSize(8); dis.setPatchStride(3)
def mid(a,b,f):
    y,x=np.mgrid[0:a.shape[0],0:a.shape[1]].astype(np.float32); u=dis.calc(lg(a),lg(b),None); v=dis.calc(lg(b),lg(a),None)
    A=cv2.remap(a,x-f*u[...,0],y-f*u[...,1],cv2.INTER_CUBIC,borderMode=cv2.BORDER_REPLICATE); B=cv2.remap(b,x-(1-f)*v[...,0],y-(1-f)*v[...,1],cv2.INTER_CUBIC,borderMode=cv2.BORDER_REPLICATE); return np.maximum(A*(1-f)+B*f,0)
O=[]; E=[]
for i in range(n):
    if step==1 or i%step==0: O.append(I[i]); continue
    a=i//step*step; b=a+step
    if b>=n: O.append(I[a]); continue
    m=mid(I[a],I[b],(i-a)/step); O.append(m); p,q=[np.clip(z,0,1).astype(np.float32) for z in (g(m,i)/255.,g(I[i],i)/255.)]; E.append([np.sqrt(((p-q)**2).mean()),np.sqrt(((g(I[a],i)/255.-q)**2).mean())])
if E: print('rms error of interpolated frames against rendered ones (0..1): %.4f; holding the last frame instead: %.4f'%tuple(np.mean(E,0)))
h,w=I[0].shape[:2]; w-=w%2; h-=h%2
p=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{w}x{h}','-r','24','-i','-','-c:v','libx264','-crf','18','-pix_fmt','yuv420p',out],stdin=subprocess.PIPE)
for i,o in enumerate(O): p.stdin.write(g(o,i)[:h,:w].copy().tobytes())
p.stdin.close(); p.wait()
D=np.mean([np.abs(np.log2(np.maximum(I[i+1],0)+.02)-np.log2(np.maximum(I[i],0)+.02)).mean(-1)>.12 for i in range(n-1)],0); print('share of the crop that changes by more than 0.12 stops from frame to frame: %.2f'%(D>.15).mean(), 'frames',n)
