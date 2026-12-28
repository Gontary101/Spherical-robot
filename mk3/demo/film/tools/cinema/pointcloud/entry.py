"""One private JE child. The signed crowd script runs unchanged, including its import order."""
import hashlib
import importlib.machinery
import importlib.util
import json
import os
from pathlib import Path
import runpy
import struct
import sys
import time

MODULE='a9291f72992e5310bd2449a9ee8a2422a546cd4ad1641d27af3f21e8bc7fe5e9'
TABLE='b831bfa4aa4315deb1c0b7b1015ed09120f21fd11f37b1c3e077c80bd18526de'
PROGRAM='2a1ac91159a6861658b0f699e1109322b91bdba7147b542bfd3b92fcf74dd745'
INPUTS={
    'robot_shots.py':'82c91025fc432069cb1d16ca57869eeb48f3424547832e1d65ca8134c0e7a0f7',
    'blender_film.py':'f588320d49abdcbb03501842f64a605a55918024d6b0ceaf2b45ba6ca42d9390',
    'people.py':'7ba4162b3abaabcd14fffda4316b69255822b94b5dcad7498b8e2a524b5e5ef3',
    'film.json':'6c9e874aea1382af0fedbdb4abbb4d65c33dc5f94e7b48a310e9c46535f82f5e',
}
FLAGS=['--width','1920','--samples','80','--noise','0.036','--minimum','16','--threads','5']

def need(ok,message):
    if not ok:raise RuntimeError('sense53 '+message)

def sha(data):
    return hashlib.sha256(data).hexdigest()

def verified(path,digest):
    data=path.read_bytes()
    need(sha(data)==digest,'unexpected '+path.name)
    return data

def plan(args,table):
    need(len(args)>=6 and args[1:3]==['sense','--root'],'scope')
    program=Path(args[0])
    root=Path(args[3])
    need(program.is_absolute() and program.name=='crowd.py' and not program.is_symlink()
         and root==program.parent/'crowd' and not root.is_symlink(),'private crowd tree')
    need(args[4:-2] in (FLAGS, FLAGS+['--output','preflight','--test']) and args[-2]=='--frames','arguments')
    pending=list(map(int,args[-1].split(',')))
    need(len(table)==120 and pending==sorted(set(pending)) and 0<=min(pending)<=max(pending)<120,'frame selection')
    calls=[]
    for k in pending:
        scan,n,h=table[k]
        if not calls or calls[-1]['scan']!=scan:
            calls.append(dict(scan=scan,frames=[],n=n,sha256=h,
                              radius_sha256=sha(struct.pack('<f',.0055)*n)))
        calls[-1]['frames'].append(k)
    return program,root/'mk3/demo/film',calls

def main():
    directory=Path(__file__).absolute().parent
    work=directory.parent
    args=sys.argv[1:]
    table=json.loads(verified(directory/'frames.json',TABLE))
    program,home,calls=plan(args,table)
    verified(program,PROGRAM)
    for name,h in INPUTS.items():verified(home/name,h)
    need(Path.cwd()==work and Path(os.environ['FILM_OUT'])==work/'root/out'
         and (home.parents[2]/'out').resolve()==(work/'root/out').resolve(),'output tree')
    module=directory/'points.py'
    source=verified(module,MODULE)
    stamp=time.time_ns()
    path=work/'sense53-events.jsonl'
    def event(tag,**items):
        record=dict(tag=tag,shot='sense',attempt=stamp,**items)
        with path.open('a',encoding='utf-8')as f:f.write(json.dumps(record,separators=(',',':'))+'\n')
        if tag!='scan':print('JE-SENSE53',json.dumps(record,sort_keys=True),flush=True)

    class Readbacks(list):
        def append(self,value):
            need(len(self)<len(calls),'extra scan')
            item=calls[len(self)]
            need(value=={key:item[key] for key in ('sha256','radius_sha256','n')},'scan readback')
            event('scan',**item)
            super().append(value)
    seen=Readbacks()

    class Install:
        """Observe the original import once, then release the import machinery."""
        def find_spec(self,fullname,path=None,target=None):
            if fullname!='robot_shots':return None
            sys.meta_path.remove(self)
            spec=importlib.machinery.PathFinder.find_spec(fullname,path)
            need(spec and Path(spec.origin)==home/'robot_shots.py','robot_shots location')
            loader=spec.loader
            original=loader.exec_module
            def load(rs):
                loader.exec_module=original
                original(rs)
                need(Path(rs.BF.__file__)==home/'blender_film.py','overlay location')
                pspec=importlib.util.spec_from_file_location('gyra_sense_points',module)
                points=importlib.util.module_from_spec(pspec)
                exec(compile(source,str(module),'exec'),points.__dict__)
                points.LOG=seen
                points.install(rs.BF,'sense')
                need(rs.BF.Overlays._points is points._points,'adapter installation')
                event('installed',entry=sha(Path(__file__).read_bytes()),adapter=MODULE,
                      inputs=INPUTS,program=PROGRAM,frame_table=TABLE,frames=args[-1],
                      backend='Blender '+rs.BF.bpy.app.version_string,
                      scope='Overlays._points storage only, native PointCloud XYZ and radius readback')
            loader.exec_module=load
            return spec

    need('robot_shots' not in sys.modules and 'blender_film' not in sys.modules,'preloaded program')
    hook=Install()
    sys.meta_path.insert(0,hook)
    sys.path[0]=str(program.parent)
    sys.argv=args
    try:
        try:runpy.run_path(str(program),run_name='__main__')
        except SystemExit as exc:
            if exc.code not in (0,None) or '--test' not in args:raise
        need(hook not in sys.meta_path,'robot_shots was not loaded')
        need(len(seen)==(0 if '--test' in args else len(calls)),'incomplete point data')
        verified(program,PROGRAM)
        event('preflight' if '--test' in args else 'complete',scans=len(seen))
    except BaseException as exc:
        event('stopped',scans=len(seen),error=type(exc).__name__)
        raise

if __name__=='__main__':main()
