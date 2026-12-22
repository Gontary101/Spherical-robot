# crop2.py out x y w h zoom exr... : the same window of several frames side by side, graded
import sys,cv2,numpy as np; sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/film'); import finish as X
o,x,y,w,h,z=sys.argv[1],*map(int,sys.argv[2:6]),float(sys.argv[6]); L=[]
for f in sys.argv[7:]: a=X.grade(X.exr(f),6)[y:y+h,x:x+w]; L.append(cv2.resize(a,None,fx=z,fy=z,interpolation=cv2.INTER_CUBIC))
cv2.imwrite(o,(np.concatenate(L,1).clip(0,1)[...,::-1]*255).astype(np.uint8),[1,95])
