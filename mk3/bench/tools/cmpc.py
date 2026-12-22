import json,sys,os
a,b=sys.argv[1:3]
for f in sorted(set(os.listdir(a))&set(os.listdir(b))):
    if f[-1]=='~': continue
    x,y=(json.load(open(os.path.join(d,f))) for d in (a,b)); 
    print(f[:-5], 'same' if all(x[k]==y[k] for k in x if k not in('ms','ms99')) else 'DIFF: '+'; '.join(f'{k} {x[k]} / {y[k]}' for k in x if x[k]!=y[k] and k not in ('ms','ms99','value')))
