"""cmp.py snapshot|now part 'name' ...: selected bench jobs of another version, short lines"""
import sys, os, importlib.util
r=sys.argv[1]; root=os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))) if r=='now' else r+'/mk3'
sp=importlib.util.spec_from_file_location('BB',root+'/bench/lowlevel.py'); B=importlib.util.module_from_spec(sp); sys.modules['BB']=B; sp.loader.exec_module(B)
B.show=lambda x: print('%s %s | %s | dep %s rest %s tip %s load %s rms %s peak %s'%('ok  ' if x['ok'] else 'FAIL',x['name'],x['value'],x['pen_mm'],x['pen_rest_mm'],x.get('tip'),x.get('loads'),x['tau_rms'],x['tau_peak']),flush=True)
m=os.environ.get('KG')
for j in B.jobs(sys.argv[2],float(m) if m else None,0):
    if any(n in j[1][1] for n in sys.argv[3:]):
        B.one(j)
