"""nw.py out scene view t0 W H spp n : what the wind costs per frame, then n frames (every second one of 24 a second) as OpenEXR"""
import sys, os, time, resource
H_ = os.getcwd(); sys.path[:0] = [H_, os.path.join(H_, '..', 'cloud')]
import bpy, bench, shots, wind
out, scene, view, t0, W, H, spp, n = sys.argv[1:9]; T00 = time.time()
os.makedirs(out, exist_ok=True); bpy.ops.wm.open_mainfile(filepath=os.path.abspath(scene), use_scripts=False); s = bpy.context.scene; c = s.cycles
kind, name = bench.device(); c.device = 'GPU' if kind else 'CPU'; c.denoising_use_gpu = bool(kind); print(kind, name, 'opened in %.0f s' % (time.time() - T00), flush=True)
s.render.resolution_x, s.render.resolution_y, s.render.resolution_percentage, c.samples, s.render.use_persistent_data = int(W), int(H), 100, int(spp), True
i = s.render.image_settings; i.media_type = 'IMAGE'; i.file_format, i.color_depth, i.exr_codec = 'OPEN_EXR', '16', 'DWAA'
_, s.camera = shots.camera(view)
if 'studio' in bpy.data.collections: bpy.data.collections['studio'].hide_render = True
s.render.use_motion_blur = True; s.render.motion_blur_shutter = .3
def blur(on):
    for o in bpy.data.objects:
        if o.type == 'MESH': o.cycles.use_motion_blur = 'fly' in o or (on and ('rig' in o or o.name.startswith(('shoot', 'ivy_leaves', 'sedge', 'fescue', 'heather', 'meadow', 'reed'))))
m = bench.Memory(); m.start()
def frame(k, w, f):
    a = time.time(); u = time.process_time(); s.frame_set(k)
    if w: wind.pose(s, float(t0) + k / 24)
    b = time.time(); v = time.process_time(); s.render.filepath = os.path.abspath(f); bpy.ops.render.render(write_still=True); return b - a, v - u, time.time() - b
def row(name, R): print('%-34s pose %.2f s (%.2f cpu), render %.1f s; frames %s; %d MB on the card' % (name, *[sum(r[i] for r in R[1:]) / len(R[1:]) for i in range(3)], ' '.join('%.1f' % r[2] for r in R), m.peak), flush=True)
blur(False); row('wind off', [frame(k, False, out + '/x.exr') for k in range(4)])
row('wind on, plants without blur', [frame(k, True, f'{out}/nb{k}.exr') for k in range(4)])
blur(True); R = []
for k in range(int(n)):
    R.append(frame(2 * k, True, f'{out}/w{k:03d}.exr'))
    if time.time() - T00 > 540: print('time over after', k + 1); break
row('wind on, plants with blur', R)
if time.time() - T00 < 430:
    s.render.resolution_x, s.render.resolution_y, c.samples = 1920, 1080, 192
    blur(False); a = frame(40, False, out + '/full_off.exr'); blur(True); b = frame(41, True, out + '/full_on.exr'); print('1920x1080, 192 samples: wind off %.1f s, wind on %.1f s + pose %.1f s; %d MB' % (a[2], b[2], b[0], m.peak), flush=True)
s.frame_set(20); wind.pose(s, float(t0) + 20 / 24); print('leaves in the air', sum('fly' in o and o.animation_data is not None for o in s.objects)); m.on = False; print('all %.0f s, %.1f GB main memory' % (time.time() - T00, resource.getrusage(resource.RUSAGE_SELF).ru_maxrss / 2**20))
