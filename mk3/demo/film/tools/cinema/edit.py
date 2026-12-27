"""Lossless source verification, optics, French titles and individually recoverable film segments."""
from pathlib import Path
import argparse,hashlib,sys,os,time,json,subprocess
from fractions import Fraction
import numpy as np
from PIL import Image
import cv2
import words

def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def dump(out, data):
    tmp=out.with_suffix('.partial')
    tmp.write_text(json.dumps(data,ensure_ascii=False,indent=1)+'\n')
    os.replace(tmp,out)

def require(cond,reason):
    if not cond: raise ValueError(reason)

def init(root):
    for name,val in dict(ROBOT=root/'robot',WORKSHOP='/content/master/workshop.blend',CAMPUS='/content/campus.blend',
                         FILM_OUT=root/'out',BPY=sys.executable,FPY=sys.executable,SEQ=root/'robot/sequence.json').items():
        os.environ.setdefault(name,str(val))
    home=root/'mk3/demo/film'
    sys.path.insert(0,str(home));os.chdir(home);cv2.setNumThreads(1)
    import finish as post
    import robot_shots as RS
    FS=post.FS
    f=FS.film()
    require(f['fps']==24 and f['total']==3043 and f['width']==1920 and f['height']==1080 and
            [s['id'] for s in f['shots']]==list(words.CAPTIONS),'unexpected edit')
    FS.shot(f,'ramp')['camera']['frame']=[0,.16]
    RS.ready(f)
    return post,f

def inventory(root):
    boxes=json.loads((root/'robot/parts.json').read_text())
    return len(boxes['parts']),len(boxes['joints']),len(boxes['cables'])

def verify_meta(root,post,f,s,folder,qual,info):
    FS=post.FS
    if info['track']:
        require(s['id']=='lane','track only for market')
        new=json.loads((root/'guide.json').read_text())
        s.update(new);s['id']='lane';s['overlays']=[]
        s['camera'].update(pos=[12.65,26.8,5.25],lens={'k':[[0,35.6],[.26,35.6],[1,39.5]]})
    require(not info['no_mist'],'unexpected mist suppression')
    require((info['shot'],info['index'],info['frames'],info['fps'],info['start'],info['speed'],info['recording'])==
            (s['id'],s['start'],s['n'],f['fps'],s['from'],s['speed'],s['rec']),'timeline changed')
    require(info['camera']==json.loads(json.dumps(s['camera'],default=lambda a:a.tolist())),'camera changed')
    require(info['source']==sha(root/'mk3/demo/rec'/(s['rec']+'.json')),'recording changed')
    require(info['cad']==FS.sha(str(root/'robot/robot.glb')),'CAD changed')
    require(info['world']==FS.sha(str(FS.world(s))),'world changed')
    require(len(info['pass_script'])==64,'no render signature')
    q=info['quality']
    require(q['h']*16==q['w']*9 and q['spp']>=info['minimum']>0 and q['w']>=1280,'resolution')
    return q

def receipt(post,f,s,folder,k):
    here=folder/f'f{k:04d}'
    meta=here.with_suffix('.json')
    item=json.loads(meta.read_text())
    require((item['k'],item['frame'],item['seed'],item['shot'],item['start'])==
            (k,k,k,s['id'],s['start']),'index')
    require(abs(item['time']-float(post.FS.rec_time(f,s,k)))<1e-7,'sample time')
    files=item['sha256']
    require('.exr' in files and set(files)<={'.exr','_mist.exr'},'invalid frame receipt')
    mist=bool(item['rooms']) and (k%2==0 or k==s['n']-1 or 'lobby' in item['rooms'])
    require(mist==('_mist.exr' in files)==Path(str(here)+'_mist.exr').exists(),'mist cadence')
    for ending,h in files.items():
        name=Path(str(here)+ending)
        require(sha(name)==h,f'corrupt render {name}')
    return item

def compose(post,f,s,k,qual,q,nparts):
    rgb=post.linear(f,s,k,qual)
    require(rgb.shape==(q['h'],q['w'],3) and np.isfinite(rgb).all(),f'invalid HDR frame {k}')
    # Keep black rubber legible against the shaded paving and the sunlit edges below clipping.
    bias={'lane':.54}.get(s['id'],0)
    im=post.grade(rgb,s['start']+k,(f['width'],f['height']),s.get('exposure',0)+bias,scene=s['scene'])
    require(np.isfinite(im).all(),f'non-finite display frame {k}')
    im=np.uint8(np.clip(im,0,1)*255+.5)
    sample=im[::6,::6,:]
    lum=cv2.cvtColor(sample,cv2.COLOR_RGB2GRAY)
    lo,mid,hi=map(float,np.percentile(lum,[2,50,98]))
    require(hi-lo>10 and mid>2 and mid<254,f'empty or clipped frame {k}')
    a=min(1.,k/(f['fps']*s['fade_in'])) if s.get('fade_in') else 1.
    b=min(1.,(s['n']-1-k)/(f['fps']*s['fade_out'])) if s.get('fade_out') else 1.
    if s['id']=='r_parts':a*=words.ease(k/9.)
    if a*b<1:im=np.uint8(im*(a*b))
    out=words.layer(post,f,s,k,im,nparts)
    return out,dict(luma=[lo,mid,hi],mean=round(float(lum.mean()),4),peak=round(float((lum>251).mean()),6))

def probe(path,count):
    st,=json.loads(subprocess.check_output(['ffprobe','-v','error','-select_streams','v','-of','json','-show_streams',str(path)]))['streams']
    require(st['codec_name']=='h264' and st['pix_fmt']=='yuv420p' and st['width']==1920 and st['height']==1080,'format')
    require(int(st['nb_frames'])==count and Fraction(st['avg_frame_rate'])==24 and
            Fraction(st['time_base'])*st['duration_ts']==Fraction(count,24),'inexact segment duration')
    require((st['color_space'],st['color_primaries'],st['color_transfer'])==('bt709',)*3,'colour metadata')
    subprocess.run(['ffmpeg','-nostdin','-v','error','-xerror','-threads','2','-i',str(path),'-f','null','-'],check=True)

def encoder(temp):
    return subprocess.Popen(['ffmpeg','-nostdin','-hide_banner','-v','error','-y','-f','rawvideo','-pix_fmt','rgb24',
        '-s','1920x1080','-framerate','24','-i','-','-vf','scale=out_color_matrix=bt709:out_range=tv,format=yuv420p',
        '-color_primaries','bt709','-colorspace','bt709','-color_trc','bt709','-color_range','tv',
        '-c:v','libx264','-preset','slow','-threads','3','-crf','15','-profile:v','high','-g','48',
        '-movflags','+faststart','-video_track_timescale','24000',str(temp)],stdin=subprocess.PIPE)

def process(root,post,f,s,qual,edition,stills=None):
    name=s['id']
    folder=root/'out/raw'/qual/name
    out=root/'out'/edition
    out.mkdir(exist_ok=True,parents=True)
    file=out/(name+'.mp4');temp=out/(name+'.partial.mp4')
    t0=time.time()
    info=json.loads((folder/'meta.json').read_text())
    q=verify_meta(root,post,f,s,folder,qual,info)
    parts,joints,cables=inventory(root)
    meta=dict(shot=name,first=s['start'],frames=s['n'],source=info,parts=parts,joints=joints,cables=cables,
              generator=sha(__file__),typography=sha(words.__file__),cad_sha256=sha(root/'robot/robot.glb'))
    report=out/(name+'.json')
    if not stills and file.exists() and report.is_file():
        last=json.loads(report.read_text())
        if all(last.get(k)==v for k,v in meta.items()) and last['sha256']==sha(file):
            probe(file,s['n'])
            print('VERIFIED',file.name,last['sha256']);return
        raise RuntimeError(f'{file.name} belongs to another edition')
    previews=[int(round(x*(s['n']-1))) for x in [.12,.31,.52,.73,.88]]
    contact=Image.new('RGB',(480*len(previews),270))
    ks=stills or range(s['n'])
    if not stills:
        require({x.name for x in folder.glob('f*.json')}=={f'f{k:04d}.json'for k in ks},'incomplete shot')
        print('BEGIN',name,s['n'],q,flush=True)
    output=encoder(temp) if not stills else None
    evidence=[]
    try:
        for k in ks:
            r=receipt(post,f,s,folder,k)
            im,r['image']=compose(post,f,s,k,qual,q,parts)
            if stills:im.save(out/f'{name}_{k:04d}.jpg',quality=96,subsampling=0)
            else:
                if k in previews:contact.paste(im.resize((480,270),Image.Resampling.LANCZOS),(previews.index(k)*480,0))
                output.stdin.write(im.tobytes())
            evidence.append(r)
            if k%24==0 or stills:print(name,k,r['image'],round(time.time()-t0,1),flush=True)
    finally:
        if output:
            output.stdin.close()
            require(output.wait()==0,'ffmpeg')
    if stills:return
    probe(temp,s['n'])
    contact.save(out/(name+'.jpg'),quality=96,subsampling=0)
    os.replace(temp,file)
    meta.update(sha256=sha(file),bytes=file.stat().st_size,seconds=round(time.time()-t0,1),images=evidence,
                sheet=sha(out/(name+'.jpg')),preview_frames=previews)
    dump(report,meta)
    print('ENCODED',name,meta['sha256'],meta['bytes'],meta['seconds'],flush=True)

if __name__=='__main__':
    a=argparse.ArgumentParser()
    a.add_argument('shots',nargs='+')
    a.add_argument('--root',type=Path,required=True)
    a.add_argument('--qual',default='cinema');a.add_argument('--edition',default='cut')
    a.add_argument('--frames',type=lambda x:list(map(int,x.split(','))))
    opts=a.parse_args();root=opts.root.resolve()
    post,f=init(root)
    for name in opts.shots:
        process(root,post,f,post.FS.shot(f,name),opts.qual,opts.edition,opts.frames)
