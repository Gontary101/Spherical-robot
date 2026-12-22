"""mkpar.py key=file.npy ... : write parameter sets into params.json"""
import sys,json,os,numpy as np
p=json.load(open('params.json')) if os.path.exists('params.json') else {}
for a in sys.argv[1:]:
    k,f=a.split('='); P=np.atleast_2d(np.load(f)) ; P=np.repeat(P,3,0) if len(P)==1 else P; p[k]=np.round(P,4).tolist()
json.dump(p,open('params.json','w'))
