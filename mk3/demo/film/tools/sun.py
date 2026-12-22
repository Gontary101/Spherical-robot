import bpy,numpy as np,sys
from mathutils import Vector
bpy.ops.wm.open_mainfile(filepath=T if (T:='/tmp/claude-0/s/525340786753/scratchpad/film/world/campus.blend') else '',use_scripts=False)
S=bpy.context.scene; print([ (o.name,o.data.type,o.data.energy) for o in S.objects if o.type=='LIGHT' and o.data.type=='SUN'])
su=next(o for o in S.objects if o.type=='LIGHT' and o.data.type=='SUN'); d=(su.matrix_world.to_3x3()@Vector((0,0,1))).normalized(); print('sun towards',[round(x,3) for x in d])
dg=bpy.context.evaluated_depsgraph_get()
def lit(p):
    r=S.ray_cast(dg,Vector(p)+d*.02,d,distance=300); return '#' if not r[0] else ('o' if any(w in r[4].name.lower() for w in ('tree','leaf','branch')) else '.')
xs=[2.2,2.6,2.9,3.2,3.6,4.2,5.0,6.0,7.5]
for z in (.1,.55):
    print('z',z,'x',xs)
    for y in np.arange(12,-14.1,-1): print('%6.1f'%y,' '.join(lit((x,y,z+(.12 if x>3 else 0))) for x in xs))
print('bollards',[tuple(round(v,2) for v in o.matrix_world.translation) for o in S.objects if 'bollard' in o.name.lower()][:30])
