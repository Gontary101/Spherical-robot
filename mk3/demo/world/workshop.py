"""The workshop in which the robot is built: scene of the shots home, inside, end. A file of its own, so that the world (campus.blend) stays as it is.

    <bpy python> workshop.py [out/workshop.blend]        collections `studio` (the workshop) and `campus` (empty); robot parts from mk3/out/robot.glb

Same room, middle (S), floor height and wall marks as studio.py. Nothing new stands within 1.5 m of the robot's path; everything rests on something.
"""
import json
import math
import os
import sys

import bpy
import mathutils
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, "..", "film")]
import bl                                                    # noqa: E402
import studio                                                # noqa: E402  (materials of the walls, S)
import town                                                  # noqa: E402
import units                                                 # noqa: E402, F401  (materials)
from bl import MB, pbr, plain                                # noqa: E402

S = studio.S
X0, X1, Y0, Y1, H = S[0] - 5.0, S[0] + 4.6, -5.0, 5.0, 4.2
ROBOT = os.path.join(HERE, "..", "..", "out")

# groups of robot parts: name -> (nodes of robot.json, look instead of the robot's own)
SEG = "shell{0}_L web{0}_L side_pad{0}_L crown_pad{0}_L"
GROUPS = dict(
    wheel=(" ".join(["shaft_L hub_L bearing0_L bearing1_L bearing2_L vring_L disc_L star_L edge_ring_L fasteners_wheel_wheelL_brass fasteners_wheel_wheelL_steel"]
                    + [SEG.format(i) for i in range(10)] + [f"stop_strip{i}_L" for i in range(10)] + [f"white_ring{i}_L" for i in range(5)]), None),
    cap=("cap_L", None),
    segment=(SEG.format(0), None),
    shell=("shell0_L web0_L", "print"),
    pad=("crown_pad0_L", None),
    drive=("drive_L snout_L circlip_L", None),
    pack=("pack_floor_L pack_frame_L pack_window_L holder_in_L holder_out_L cells_L cell_ends_L strips_in_L strips_out_L bms_L pack_fuse_L", None),
    arm=("arm_hub_F arm_tube_F arm_tip_F arm_journal_F arm_trunnion_F fasteners_arm_armF_steel", None),
    skate=("tip_shaft_F skate_core_F0 skate_tread_F0 skate_cap_F0 tip_clutch_F0 skate_core_F1 skate_tread_F1 skate_boss_F1 skate_cap_F1 tip_clutch_F1", None),
    frame=("plate_L plate_R belly_pan deck bulkhead_F bulkhead_R rim_arch_L rim_arch_R", None),
)
plain("print_grey", (0.235, 0.235, 0.23), 0.78, noise=0.10, scale=26, bump=0.0002, bscale=900)


def parts():
    """{group: mesh}, in robot axes, metres; the robot's own materials under other names (the film brings the robot with the first ones)."""
    import robot_materials as RM
    meta = json.load(open(os.path.join(ROBOT, "robot.json")))["nodes"]
    want = {n: g for g, (names, _) in GROUPS.items() for n in names.split()}
    old = set(bpy.data.objects)
    bpy.ops.import_scene.gltf(filepath=os.path.join(ROBOT, "robot.glb"), merge_vertices=False)
    new = [o for o in bpy.data.objects if o not in old]
    C = np.array([[1, 0, 0], [0, 0, 1], [0, -1, 0]], float)    # as robot_materials.load: the file is z up
    got = {}
    for o in new:
        if o.type != "MESH":
            continue
        n = next((q for q in (o.name, o.name.rsplit(".", 1)[0], o.parent.name if o.parent else "") if q in meta), None)
        if n in want:
            W = np.array(o.matrix_world)
            me = o.data.copy()
            co = np.empty(3 * len(me.vertices))
            me.vertices.foreach_get("co", co)
            co = (co.reshape(-1, 3) @ W[:3, :3].T + W[:3, 3]) @ C.T
            no = None
            if me.has_custom_normals:
                no = np.empty(3 * len(me.loops))
                me.loops.foreach_get("normal", no)
                no = no.reshape(-1, 3) @ W[:3, :3].T @ C.T
            me.vertices.foreach_set("co", co.ravel())
            if no is not None:
                me.normals_split_custom_set(no.tolist())
            got[n] = me
    for o in new:
        bpy.data.objects.remove(o)
    lost = [n for n in want if n not in got]
    if lost:
        print("  robot.glb has no", ", ".join(lost))
    out = {}
    for g, (names, look) in GROUPS.items():
        obs = []
        for n in names.split():
            if n in got:
                me = got[n].copy()
                me.materials.clear()
                me.materials.append(bl.mat("print_grey") if look == "print" else RM.material(meta[n]["look"], n))
                q = bpy.data.objects.new("part", me)
                if meta[n]["look"] == "rubber":
                    RM.crown(q)
                obs.append(q)
        out[g] = bl.join(obs, "part_" + g).data
    for m in bpy.data.materials:
        if m.name.startswith("R_"):
            m.name = "W_" + m.name[2:]
    return out
