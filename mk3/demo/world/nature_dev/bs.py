"""bs.py <build_scene arguments>: build_scene.py with green_new.py and wind_new.py in the place of green.py and wind.py"""
import importlib.util, sys, os, runpy
W='/home/user/Spherical-robot/mk3/demo/world'; H=os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0,W)
for n in ('wind','green'):
    p=importlib.util.spec_from_file_location(n,os.path.join(H,n+'_new.py')); m=importlib.util.module_from_spec(p); sys.modules[n]=m; p.loader.exec_module(m)
sys.argv=[os.path.join(W,'build_scene.py')]+sys.argv[1:]; runpy.run_path(sys.argv[0],run_name='__main__')
