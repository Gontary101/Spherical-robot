import sys, cv2, numpy as np; sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/film'); import finish as X
out=X.grade(X.exr(sys.argv[1]),6); cv2.imwrite(sys.argv[2],(out[...,::-1]*255).astype(np.uint8),[1,95])
