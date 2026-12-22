import sys, cv2, numpy as np; sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/film'); import finish as X
im=X.exr(sys.argv[1]); h,w=im.shape[:2]; out=X.grade(im,0,(w,h),film=False); z=float(sys.argv[3]) if len(sys.argv)>3 else 1
out=(out[...,::-1]*255).astype(np.uint8); out=cv2.resize(out,None,fx=z,fy=z,interpolation=cv2.INTER_CUBIC) if z!=1 else out; cv2.imwrite(sys.argv[2],out,[1,94])
