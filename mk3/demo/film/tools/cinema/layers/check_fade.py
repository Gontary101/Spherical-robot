"""Contrôle additionnel en lecture seule du fondu rolling. Usage avec le Python Blender de production.
    python -B check_fade.py CHEMIN_CPU_354.exr CHEMIN_GPU_354.exr > rapport.json
Seules les images de scène existantes sont lues. Les liens privés sont supprimés à la fin.
Les trois comparaisons officielles de rolling et la chaîne de provenance restent séparées.
"""
import argparse, contextlib, hashlib, json, os, sys, tempfile
from pathlib import Path
from types import SimpleNamespace
for variable in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS','NUMEXPR_NUM_THREADS','NUMBA_NUM_THREADS'):
    os.environ[variable]='1'
sys.dont_write_bytecode=True
HERE=Path(__file__).resolve().parent
C=HERE.parent
ROOT=Path(os.environ['ROOT']).resolve()
RAW=ROOT/'out/raw/cinema/rolling'
PREFLIGHT=ROOT/'out/raw/preflight/rolling/meta.json'
BPY=Path(sys.executable)

sys.path[:0]=[str(C/'layers'),str(C)]
import numpy as np
import cv2, edit, metrics
from combine import need, sha, read
cv2.setNumThreads(1)
PINS={
    'edition':'4a5c28866ebe16c8b18a86141e1bb3e9680e871ba1ee970e55e568ffea74a97e',
    'limits':'73f6f010df0d1a2f08a83ed07f3e889a24062ac8a9af0027b16eaf66526ce75f',
    'metrics':'d49a89aea867d3f1f9b38c04787743a1ffe149208457396b84a9914bb0d63d7f',
    'air':'0e7313482577f2333fc992ae3b42ae4155929bb1357f01a1ba9ddf0eef12ff2e',
    'finish':'9868ac32eba29a2d0e04fe911a75f0578f813a2a56be45abad6281c512492372',
    'filmspec':'59c1c845cf44aeb9cbaa970f163efa39ca27f7c3b88b0078c7b37ff248662d9d',
    'ocio':'6a3ebdc460f052419c87c3ecba049c2ee578e19494995ac20fd4c99286c63998',
    'cpu354':'fddca8910b9a6a16845724e80d2e0d240ffb7f8b62d170796583c40935add3a0',
    'mist352':'50884fb84e5a341a27093ca6a25a432e2a7349bf899df931a23c74e49e785012',
}
def initialize():
    for k in ('FILM','LIGHT','SCENE','REC','ROBOT_OF','OCIO_CONFIG'):
        os.environ.pop(k,None)
    os.environ.update(CAMPUS=os.environ['CAMPUS'],WORKSHOP=os.environ['WORKSHOP'],
                      BPY=str(BPY),FPY=sys.executable,FILM_OUT=str(ROOT/'out'),ROBOT=str(ROOT/'robot'),
                      SEQ=str(ROOT/'robot/sequence.json'))
    edition=read(C/'edition.json')
    need(sha(C/'edition.json')==PINS['edition'] and sha(edit.__file__)==edition['scripts']['editor'],'édition')
    need(sha(C/'layers/limits.json')==PINS['limits'] and sha(metrics.__file__)==PINS['metrics'],'mesures')
    metrics.test_formula()
    cwd=Path.cwd()
    try:
        with contextlib.redirect_stdout(sys.stderr):
            post,film=edit.init(ROOT)
            import air
    finally:
        os.chdir(cwd)
    for k,p in [('air',air.__file__),('finish',post.__file__),('filmspec',post.FS.__file__),('ocio',post.OCIO_CONFIG)]:
        need(sha(p)==PINS[k],'programme '+k)
    s=post.FS.shot(film,'rolling')
    meta=read(PREFLIGHT)
    need(meta['pass_script']==edition['scripts']['picture'] and meta['source']==edition['takes']['rolling']
         and meta['mist']==10 and not meta['no_mist'] and meta['quality']['w']==1920
         and (s['n'],s['start'],s['scene'],s['from'],s['speed'])==(384,1459,'campus',33.5,1.0),'prise')
    edit.verify_meta(ROOT,post,film,s,RAW,'cinema',meta)
    gain=post.FS.mist(s)
    need(gain==.8 and air.DEPTH==100,'densité')
    pose={}
    for k in (352,353,354,355):
        c=post.FS.camera(film,s,k)
        M=np.eye(4); M[:3,3]=c['pos']; M[:3,:3]=c['R']
        rooms=list(air.rooms(SimpleNamespace(matrix_world=M)))
        need(rooms==(['square'] if k<355 else []),'chambres')
        pose[k]=dict(camera=M.tolist(),optical=[c['lens'],c['focus'],c['fstop']],rooms=rooms,
                     weight=air.weight(M),cosine=air.towards_sun(M))
    return post,film,s,air,meta,pose

def digest(array):
    return hashlib.sha256(np.ascontiguousarray(array).view(np.uint8)).hexdigest()

def differences(a,b):
    diff=np.abs(np.subtract(a,b,dtype=np.float32))
    return dict(mean=float(diff.mean(dtype=np.float64)),p99=float(np.percentile(diff,99)),maximum=float(diff.max()))

def check_layer(air,path):
    light,z=air.read(str(path))
    need(light.shape==(540,960,3) and z.shape==(540,960) and np.isfinite(light).all() and np.isfinite(z).all(),
         'forme ou valeurs EXR '+path.name)
    need(-1<float(z.min())<=float(z.max())<101 and z.max()>0,'profondeur '+path.name)
    stats=dict(sha256=sha(path),bytes=path.stat().st_size,z_m=[float(z.min()),float(z.max())],
               z_nonzero=int(np.count_nonzero(z)),light_max=float(light.max()),light_nonzero=int(np.count_nonzero(light)),
               positive_light=bool(light.max()>0))
    return light,z,stats

def verify_cpu(stats):
    need(stats['sha256']==PINS['cpu354'] and stats['bytes']==1909057 and stats['light_nonzero']==0
         and stats['z_nonzero']==269755 and stats['z_m'][0]==0 and abs(stats['z_m'][1]-27.750739455223083)<.00001,
         'EXR CPU différent du relevé initial')

def views(temp,raw,cpu,gpu):
    # Le code air.between reconstruit les noms à partir de la chaîne du chemin non résolu.
    # Les deux vues partagent toutes les images de base et la couche 352.
    need(not (raw/'f0353_mist.exr').exists(),'couche impaire inattendue')
    folders={}
    for device,volume in [('cpu',cpu),('gpu',gpu)]:
        p=temp/device
        p.mkdir()
        for k in (352,353,354):
            stem=f'f{k:04d}'
            (p/(stem+'.exr')).symlink_to((raw/(stem+'.exr')).resolve(strict=True))
            if device=='gpu':
                (p/(stem+'.json')).symlink_to((raw/(stem+'.json')).resolve(strict=True))
        (p/'f0352_mist.exr').symlink_to((raw/'f0352_mist.exr').resolve(strict=True))
        (p/'f0354_mist.exr').symlink_to(volume.resolve(strict=True))
        folders[device]=p
    return folders

def validate_receipts(post,film,s,folder,hashes):
    records={}
    for k in (352,353,354):
        r=edit.receipt(post,film,s,folder,k)
        need(r['rooms']==['square'],'chambre reçue')
        need(r['sha256'].get('_mist.exr')==hashes.get(k),'source de brume '+str(k))
        records[k]=r
    return records

def compare(post,film,s,air,pose,folders,records):
    gain=post.FS.mist(s)
    stops=s.get('exposure',0)
    previous=None
    results={}
    for k in (353,354):
        n=s['start']+k
        fade=pose[k]['weight']
        rgb=post.exr(str(folders['gpu']/f'f{k:04d}.exr'))
        need(rgb.shape==(1080,1920,3) and np.isfinite(rgb).all(),'image de base')
        hdr={};grade={}
        for dev,p in folders.items():
            filepath=p/f'f{k:04d}_mist.exr'
            need(filepath.exists()==(k==354),'cadence '+dev)
            # Comme finish.linear, air.apply utilise directement 354 ou le flux optique des deux voisines pour 353.
            x=np.asarray(air.apply(rgb,str(filepath),gain,attenuation=fade),np.float32)
            need(x.shape==rgb.shape and np.isfinite(x).all(),'résultat linéaire')
            hdr[dev]=x
            y=post.grade(x,n,(1920,1080),stops,scene='campus')
            need(y.shape==rgb.shape and np.isfinite(y).all(),'étalonnage')
            grade[dev]=np.uint8(np.clip(y,0,1)*255+.5)
            del y,x
        delta= differences(hdr['cpu'],hdr['gpu'])
        del hdr,rgb
        scores,previous=metrics.metrics(grade['gpu'],grade['cpu'],previous)
        need(set(scores)==set(metrics.limits['zones']) and all(('temporal_rms' in a)==(k==354) for a in scores.values()),
             'couverture des mesures')
        diff=np.abs(grade['gpu'].astype(np.int16)-grade['cpu'])
        results[k]=dict(frame=n,seed=k,settings=dict(gain=gain,attenuation=fade,stops=stops),
                        beauty_sha256=records[k]['sha256']['.exr'],linear_absolute_difference=delta,
                        cpu_rgb_sha256=digest(grade['cpu']),gpu_rgb_sha256=digest(grade['gpu']),
                        changed_pixels=int(np.count_nonzero(np.any(diff!=0,axis=2))),max_code_error=int(diff.max()),
                        scores=scores)
        del diff,grade
    return results

def run(cpu,gpu):
    cpu,gpu=(p.resolve(strict=True) for p in (cpu,gpu))
    need(not cpu.samefile(gpu),'deux chemins vers un seul fichier')
    post,film,s,air,meta,pose=initialize()
    need(read(RAW/'meta.json')==meta,'précontrôle')
    retained=RAW/'f0354_mist.exr'
    need(retained.is_file() and sha(retained)==sha(gpu),'le volume GPU diffère de la couche retenue')
    gpu=retained.resolve(strict=True)
    need(not gpu.samefile(cpu),'la référence CPU doit rester distincte du rendu GPU')
    source=[cpu,gpu,RAW/'meta.json',RAW/'f0352_mist.exr']+[RAW/f'f{k:04d}.{ext}' for k in (352,353,354) for ext in ('json','exr')]
    originals=[sha(p) for p in source]
    c,zc,sc=check_layer(air,cpu)
    g,zg,sg=check_layer(air,gpu)
    verify_cpu(sc)
    layer_diff=dict(light=differences(c,g),depth_m=differences(zc,zg))
    del c,g,zc,zg
    with tempfile.TemporaryDirectory(prefix='fade-') as tmp:
        folders=views(Path(tmp),RAW,cpu,gpu)
        records=validate_receipts(post,film,s,folders['gpu'],{352:PINS['mist352'],354:sg['sha256']})
        measurements=compare(post,film,s,air,pose,folders,records)
    need(originals==[sha(p) for p in source],'entrée modifiée en cours de mesure')
    ok=all(not scores['fail'] for result in measurements.values() for scores in result['scores'].values())
    return dict(scope='supplementary_rolling_fade_only',shot='rolling',within_limits=ok,checker_sha256=sha(__file__),
                pins=PINS,limits=metrics.limits,preflight_sha256=sha(PREFLIGHT),receipt_sha256={k:sha(RAW/f'f{k:04d}.json') for k in records},
                native_gpu_matches_staged_receipt=True,native_gpu_file_also_present=retained.exists(),
                cpu_reference_matches_sha256=True,cpu=sc,gpu=sg,layer_delta=layer_diff,
                poses=pose,measurements=measurements,temporal_pair=[353,354],
                environment=dict(numpy=np.__version__,opencv=cv2.__version__,python=sys.version.split()[0]))

if __name__=='__main__':
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('cpu',type=Path)
    cli.add_argument('gpu',type=Path)
    args=cli.parse_args()
    report=run(args.cpu,args.gpu)
    print(json.dumps(report,indent=2,ensure_ascii=False,allow_nan=False))
    if not report['within_limits']: raise SystemExit(2)
