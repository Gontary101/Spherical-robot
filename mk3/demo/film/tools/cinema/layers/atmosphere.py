"""Render only the physically computed Cycles volume-direct and depth passes of specified frames."""
import os, sys, json, time, gc, runpy, hashlib, subprocess, tempfile
from pathlib import Path
w=Path('/content/rescue47_finish52')
here=Path(__file__).resolve().parent
c=w/'program/mk3/demo/film/tools/cinema'
sys.path.insert(0,str(c))
import produce as p
from produce import need, sha
read=p.deliver.read
edition='4a5c28866ebe16c8b18a86141e1bb3e9680e871ba1ee970e55e568ffea74a97e'
def parts(temp, s, spec, paths, home, studio, campus):
    root,prog=home,c/'reel.py'
    name=p.deliver.pass_name(s)
    args=p.render_args
    if s=='lane':
        root=p.lane_tree(home,temp/'lane',spec,paths)
        prog=temp/'lane.py'
        prog.write_bytes(p.lane_program(spec))
    elif s=='desk':
        root=p.crowd_tree(home,temp/'crowd',spec,paths)
        prog=temp/'library.py'
        prog.write_bytes(p.library_program(spec))
    else:need(s in ('zebra','rolling'),'unplanned set')
    need(sha(prog)==spec['scripts'][name],'script')
    return root,prog
def main(s):
    need(here.parent==w and (w/'owner').read_text()=='GYRA47','work root')
    need(sha(c/'edition.json')==edition,'edition')
    spec, paths=p.contract()
    base=w/'root'
    campus=w/'worlds/campus.blend'
    studio=w/'worlds/studio.blend'
    p.check_inputs(base,paths,{'campus':campus},spec)
    proof=read(base/'out/raw/preflight'/s/'meta.json')
    plan=read(here/'cadence.json')[s]
    due=plan['due']
    need(due==sorted(set(due)) and 0<=min(due)<=max(due)<plan['n']==proof['frames'] and proof['mist']==10 and not proof['no_mist'],'cadence')
    from types import SimpleNamespace
    env=p.environment(SimpleNamespace(root=base,campus=campus,studio=studio,python=Path(sys.executable),device='CPU'))
    os.environ.clear()
    os.environ.update(env)
    with tempfile.TemporaryDirectory(dir=here) as path:
        root,prog=parts(Path(path),s,spec,paths,base,studio,campus)
        sys.path.insert(0,str(root/'mk3/demo/film'))
        import robot_shots as RS
        RS.BF.DIET=False
        args=p.render_args(spec,root,s,prog,'render')
        args[args.index('--threads')+1]='8'
        sys.argv=[str(a) for a in args]+['--output','atmosphere','--frames',','.join(str(k) for k in due)]
        source=prog.read_text()
        marker='\nfor k in frames:\n'
        need(source.count(marker)==1 and source.count('act.overlays.update(k);act.goto(S,k);BF.lens(F,s,S,k);S.cycles.seed=k')==1,'unknown frame structure')
        env={'__name__':'__main__','__file__':str(prog)}
        exec(compile(source.split(marker)[0],str(prog),'exec'),env)
        S,act,BF,F,shot,out,q,fs=[env[k] for k in ('S','act','BF','F','s','path','q','FS')]
        import numpy as np
        need(read(out/'meta.json')==proof and list(env['frames'])==due and env['params']==proof,'different camera, clock or quality')
        need(out.resolve()==base/'out/raw/atmosphere'/s and BF is RS.BF and act.air,'path')
        need(sha(BF.__file__)==paths['mk3/demo/film/blender_film.py'] and sha(act.air.__file__)==paths['mk3/demo/world/air.py'],'imports')
        cfg=BF.profile(S,q)
        need(cfg['version']==[5,0,1] and cfg['device']=='CPU' and not cfg['diet'] and cfg['engine']=='CYCLES','backend')
        job=dict(device=cfg,script=sha(__file__),air=sha(act.air.__file__),cadence=sha(here/'cadence.json'),program=sha(prog),
                 edition=edition,planned=due,threads=S.render.threads,layer={'sample_count':10,'seed':'frame','percent':50,'depth_m':100})
        def save(path,obj):
            t=path.with_suffix('.partial')
            data=json.dumps(obj,sort_keys=True,allow_nan=False)
            if path.exists():need(read(path)==json.loads(data),'mismatching receipt')
            else:t.write_text(data);os.replace(t,path)
        save(out/'layers.json',job)
        for k in due:
            prefix=f'f{k:04d}'
            receipt=out/(prefix+'.air')
            layer=out/(prefix+'_mist.exr')
            if receipt.exists():
                row=read(receipt)
                need(row['k']==k and row['sha256']==sha(layer) and row['recipe']==sha(out/'layers.json'),'bad resume')
                continue
            t=time.monotonic()
            act.overlays.update(k);act.goto(S,k);BF.lens(F,shot,S,k);S.cycles.seed=k
            rooms=list(act.air.rooms(S.camera)) if fs.mist(shot) else []
            need(rooms and sorted(rooms)==sorted([name for name,intervals in plan['rooms'].items() if any(i<=k<=j for i,j in intervals)]) and act.air.due(k,shot['n'],S.camera),'rooms')
            matrix=list(map(list,S.camera.matrix_world))
            optical=[S.camera.data.lens,S.camera.data.dof.focus_distance,S.camera.data.dof.aperture_fstop]
            start=time.monotonic()
            tmp=out/(prefix+'.tmp.exr')
            reported=act.air.mist(S,S.camera,str(tmp),samples=proof['mist'],seed=k)
            runtime=time.monotonic()-start
            need(list(reported)==rooms and (S.cycles.seed,S.cycles.samples,S.render.resolution_percentage)==(k,q['spp'],100),'render')
            rgb,z=act.air.read(str(tmp))
            need(rgb.shape==(540,960,3) and z.shape==(540,960) and np.isfinite(rgb).all() and np.isfinite(z).all(),'layers')
            data=dict(k=k,frame=k,seed=k,shot=s,rooms=rooms,time=round(float(fs.rec_time(F,shot,k)),8),camera=matrix,optical=optical,
                      prepare=round(start-t,3),mist=round(runtime,3),seconds=round(time.monotonic()-t,3),
                      sha256=sha(tmp),bytes=tmp.stat().st_size,recipe=sha(out/'layers.json'),
                      z_range=[float(z.min()),float(z.max())],light=[float(rgb.min()),float(rgb.mean()),float(rgb.max())])
            need(-1<z.min()<=z.max()<101 and rgb.max()>0,'bounds')
            os.replace(tmp,layer)
            save(receipt,data)
            print('MIST',s,k,data['seconds'],data['mist'],data['bytes'],rooms,data['z_range'],data['light'],flush=True)
        print('DONE',s,len(due),flush=True)
if __name__=='__main__':main(sys.argv[1])
