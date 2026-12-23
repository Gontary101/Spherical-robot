# kerbs: k1.py procs 'h,up;...' 'v,...' 'map shifts mm,... or t' seeds   env SN
import os,sys; Z_=sys.argv[:]; os.chdir(os.environ['SN']+'/bench/tools'); sys.argv=['release.py']; src=open('release.py').read().split("if __name__=='__main__'")[0]; exec(src)
import multiprocessing as mp
if __name__=='__main__':
    J=[]
    for hu in Z_[2].split(';'):
        h,u=hu.split(','); h=float(h)/1e3
        for v in map(float,Z_[3].split(',')):
            for e in Z_[4].split(','):
                for s in range(int(Z_[5])): J.append(('%s %.0f mm, %.2f m/s, map %s'%('up' if u=='u' else 'down',h*1e3,v,e),'kerb',(h,u=='u'),dict(v=v,T=30,seed=s,noise=e!='t' or s>0,mapped=None if e=='t' else (.005,float(e)/1e3,1000*s+int(h*1e3)))))
    with mp.Pool(int(Z_[1])) as P:
        for r in P.imap(job,J,chunksize=1): print(r['case'],r['seed'],r['ok'],r['value'],'over',worst(r),'front %d rear %d side %d edge %d body %.1f never %.2f'%(r['front'],r['rear'],r['side'],r['edge'],r['body'],r['never']),flush=True)
