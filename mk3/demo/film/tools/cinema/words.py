"""French captions and measured quantities for the 24 fps engineering film."""
from functools import lru_cache
import math
import numpy as np
from PIL import Image, ImageDraw

# Text stays clear of the wheel on the left of the ramp and of the guide down the middle.
CAPTIONS = {
    'r_parts':    ('GYRA Mk3', '{parts} pièces  ·  Simulation numérique'),
    'r_assembly': ('Assemblage', 'Du châssis aux deux hémisphères'),
    'r_drive':    ('Transmission', 'Un moteur par roue'),
    'r_arm':      ('Bras rétractables', 'Verrouillage à ressort'),
    'r_pack':     ('Énergie', 'Deux batteries de 39 cellules'),
    'r_clear':    ('Sous la coque', 'Vue par transparence'),
    'r_section':  ('Coupe axiale', ''),
    'home':       ('Déploiement', ''),
    'wide':       ('Le campus', 'Extraits de trajets simulés'),
    'zebra':      ('Traversée', ''),
    'kerb_low':   ('Bordure abaissée', 'Ressaut de 30 mm'),
    'people':     ('Parmi les piétons', ''),
    'sense':      ('Perception 3D', 'Nuage de points, relief et trajectoire'),
    'rolling':    ('Équilibre sur deux roues', 'Bras relevés sur piste fermée'),
    'ramp':       ('Rampe à 8°', ''),
    'stairs':     ('Sept marches de 129 mm', 'Les trois dernières marches'),
    'push':       ('Choc latéral', ''),
    'getup':      ('Redressement', ''),
    'cafe':       ('En terrasse', ''),
    'desk':       ('À la bibliothèque', ''),
    'lane':       ('Suivi du guide', 'Marché  ·  Essai coopératif'),
    'end':        ('GYRA Mk3', 'Gravité   /   Bande originale'),
}
CHAPTERS = {
    'r_parts': '01    CONCEPTION', 'home':'02    DÉPLOIEMENT',
    'wide': '03    NAVIGATION', 'rolling':'04    ÉQUILIBRE',
    'ramp':'05    FRANCHISSEMENT', 'push':'06    STABILITÉ',
    'cafe':'07    EN VILLE',
}
MESSAGES = {
    'Go to: on the fastest way': 'Trajet le plus rapide',
    'Done: at the goal':'Étape atteinte',
    'Go to: turning towards the way':'Alignement sur le trajet',
    'At the road: looking both ways':'Contrôle des deux côtés',
}
LABELS = {'speed':'VITESSE', 'pitch':'TANGAGE', 'height':'DÉNIVELÉ', 'climbed':'DÉNIVELÉ'}
W,H = 1920,1080
WHITE = (253,252,248)
SMOKE = (224,231,236)
AMBER = (255,171,97)

def ease(x):
    x = float(np.clip(x,0.,1.))
    return x*x*(3-2*x)

@lru_cache(maxsize=8)
def veil(side,deep):
    # A corner gradient leaves the middle of the frame undimmed.
    y,x = np.ogrid[:H,:W]
    if side == 'right': x = W-1-x
    t = np.clip((y - (H-390)) / 330,0,1)
    g = np.clip((deep+370-x)/425,0,1)
    rgb = np.empty((H,W,4),np.uint8)
    rgb[:,:,:3] = [5,10,16]
    rgb[:,:,3] = (195*t**1.25*g).round()
    return Image.fromarray(rgb)

def decimal(q,digits):
    a=round(float(q),digits)
    if a==0:a=0.
    return f'{a:.{digits}f}'.replace('.',',').replace('-','−')

def overlay(post,F,s,k,parts):
    FS=post.FS
    name=s['id']
    n=s['n']; a=k/F['fps']; b=(n-1-k)/F['fps']
    # The figures remain until the final beat of every measured segment.
    opening=name=='r_parts'; closing=name=='end'
    title,body=CAPTIONS[name]
    if name=='lane' and s['rec']!='follow_leg4':
        title,body='Au marché',''
    body=body.format(parts=f'{parts:,}'.replace(',',' '))
    chapter=CHAPTERS.get(name,'')
    if name=='home':title,body='Sortie des bras',''
    if name=='people':title,body='Piétons',''
    if name=='push':title,body='Impact du ballon',''
    r=FS.shot_rec(s)
    t=float(FS.rec_time(F,s,k))
    if s.get('say'):
        m=FS.latest(r['say'],t*r['hz'])
        if m and m not in MESSAGES:raise ValueError(f'untranslated controller event {m!r}')
        if m:body=MESSAGES[m]
    # The assembly shot runs for nine seconds. Leave most of its choreography unobstructed.
    length=4.2 if body else 3.25
    if name in ('stairs','rolling'):length=5.
    if name in ('zebra','people'):length=n/F['fps']
    title_alpha=ease(min((a+.04)/.38,b/.32,(length-a)/.45))
    meter_alpha=ease(min(a/.24,b/.27))
    K=Image.new('RGBA',(W,H))
    if closing:title_alpha=ease(min(a/.32,b/.78))
    if title_alpha>0:
        large=opening or closing
        shift=round((1-ease(a/.54))*10)
        width=590 if opening else 560 if name=='lane' else 745 if name in ('rolling','stairs','wide','sense') else 610
        A=veil('left',width if width in (560,590,610,745) else 610).copy()
        d=ImageDraw.Draw(A)
        # Keep the orange line separate from the title so its edge stays crisp at small sizes.
        x=90
        y=(948 if body else 994)+shift
        h=72 if large else 49
        if chapter:
            mark=y-(91 if large else 72)
            d.rectangle((x,mark-10,x+39,mark-7),fill=AMBER)
            post.text(d,(x+59,mark),chapter,'Medium',19,WHITE,spacing=2.3)
        post.text(d,(x-3,y),title,'SemiBold' if large else 'Medium',h,WHITE,spacing=1.3 if large else 0)
        if body:post.text(d,(x,1002+shift),body,'Regular',28,SMOKE)
        if closing:
            A=Image.alpha_composite(veil('right',900),A)
            d=ImageDraw.Draw(A)
            for i,line in enumerate(s['credits']):
                post.text(d,(W-86,936+32*i),line,'Regular',20,SMOKE,'rs')
        A.putalpha(A.getchannel('A').point(lambda x:int(x*title_alpha+.5)))
        K=A
    if meter_alpha and s.get('telemetry'):
        A=veil('right',278).copy()
        d=ImageDraw.Draw(A)
        q,=s['telemetry']
        z=FS.telemetry(r,t,q['v'],FS.rec_time(F,s,0))
        value=decimal(z,q.get('digits',1))
        x=W-87
        post.text(d,(x,1005),LABELS[q['v']],'Medium',18,SMOKE,'rs',spacing=2.25)
        unit=post.text(d,(x,964),q['unit'],'Regular',29,WHITE,'rs')
        post.text(d,(x-unit-13,966),value,'Light',68,WHITE,'rs')
        A.putalpha(A.getchannel('A').point(lambda x:int(x*meter_alpha+.5)))
        K=Image.alpha_composite(K,A)
    return K

def layer(post,F,s,k,rgb,parts):
    canvas=Image.fromarray(rgb).convert('RGBA')
    return Image.alpha_composite(canvas,overlay(post,F,s,k,parts)).convert('RGB')
