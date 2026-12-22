import sys; sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/film')
sys.path.insert(0,'/home/user/Spherical-robot/mk3/demo/world'); import layout as L; import finish as FI, numpy as np; from PIL import Image
for p in sys.argv[1:]:
    im=FI.exr(p)[0]; Image.fromarray((FI.grade(im,0,(im.shape[1],im.shape[0]),L.EXPOSURE,L.LOOK)*255).astype(np.uint8)).save(p[:-4]+'.jpg',quality=93); print(p[:-4]+'.jpg',im.shape)
