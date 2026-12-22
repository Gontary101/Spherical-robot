"""mkpar.py key=file.npy ... : write parameter sets (tables of numbers, one row) into params.json, which stairs.py reads. All of them: python3 mkpar.py up=cma1.npy back=back.npy"""
import sys,json,os,numpy as np
H=os.path.dirname(os.path.abspath(__file__)); f=os.path.join(H,'params.json'); p={}
if os.path.exists(f): p={k:v for k,v in json.load(open(f)).items() if k in ('up','back')}
for a in sys.argv[1:]:
    k,t=a.split('='); p[k]=[float(v) for v in np.atleast_2d(np.load(t))[0]]
json.dump(p,open(f,'w')); print({k:len(v) for k,v in p.items()})
