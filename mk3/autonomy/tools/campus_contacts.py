"""Reconstruct collision primitives on the 60 Hz recorded camera samples.

Separate from the accepted substep contact history and the film mesh checks.
Distances are signed MuJoCo distances at rounded body poses. The campus
ground supports are omitted. All moving furniture follows its recorded pose.
Use the same extracted simulation package as the recording on PYTHONPATH.
"""
from pathlib import Path
import argparse
import hashlib
import json
import sys

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

if __name__ == "__main__" and not any((Path(p)/"play.py").is_file() for p in sys.path):
    sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import play
import simworld


def candidates(center, extent, i, j, margin):
    """Frame indices with AABB separation within the reporting margin."""
    return np.flatnonzero((np.abs(center[i] - center[j]) <= extent[i]+extent[j]+margin).all(axis=1))


def rotations(q):
    return Rotation.from_quat(np.roll(q, -1, axis=-1)).as_matrix()


class CollisionReplay:
    def __init__(self, mission):
        specs = play.Stage({}, [], True).actors.specs
        if mission == "follow_me":
            specs.append(play.person("guide", [(0., 0.)]*2))
        elif mission != "daily_round":
            raise ValueError("unrecognized actor order")
        w = play.Q.Quarter((18.4, -1.2), 0., True, play.Actors(specs))
        robot = w.model(simworld.M, simworld.MAST)
        m, d = robot.m, robot.d
        self.model, self.data, self.mast = m, d, robot.mast0[1]
        mj.mj_forward(m, d)
        self.names = [m.geom(i).name for i in range(m.ngeom)]
        self.bodies = [m.body(i).name for i in range(m.nbody)]
        self.specs, self.mission = specs, mission
        self.solids = play.Q.fingerprint(w.G, w.q)
        self.kept = np.array([i for i in range(m.ngeom) if self.names[i] not in w.ground_names
                              and self.names[i] != "park" and m.geom_contype[i] | m.geom_conaffinity[i]])
        self.alpha = rotations(m.geom_quat)

    def tracks(self, rec):
        if (rec["info"]["mission"] != self.mission or rec["hz"] != 60
                or self.solids != play.Q.fingerprint(rec["geoms"], json.loads(
                    (Path(play.Q.DEMO)/"world"/"quarter.json").read_bytes()))):
            raise ValueError("scene or camera mismatch")
        if rec["info"].get("actors", [a["name"] for a in self.specs]) != [a["name"] for a in self.specs]:
            raise ValueError("actor order changed")
        m = self.model
        n = len(rec["t"])
        p = np.asarray(rec["people"], float)
        if p.shape != (n, len(self.specs), 5):
            raise ValueError("actor rows missing")
        poses, hidden = {}, {}
        for collection in ("bodies", "dyn"):
            for name, row in rec[collection].items():
                a = np.reshape(row, (-1, 7))
                if len(a) not in ((1, n) if collection == "dyn" else (n,)):
                    raise ValueError("missing poses for "+name)
                poses[name] = a[:, :3], rotations(a[:, 3:])
        for j, spec in enumerate(self.specs):
            xyz = p[:, j, :3].copy()
            hidden[spec["name"]] = xyz[:, 2] == play.AWAY
            xyz[:, 2] += spec["size"][-1]
            poses[spec["name"]] = xyz, np.eye(3)[None]
        poses["world"] = np.zeros((1, 3)), np.eye(3)[None]
        center, extent, position, axes, kind = {}, {}, {}, {}, {}
        lower, upper = np.zeros((m.ngeom, 3)), np.zeros((m.ngeom, 3))
        for i in self.kept:
            name = self.bodies[m.geom_bodyid[i]]
            kind[i] = ("robot" if name in rec["bodies"] else "static" if name == "world"
                       else "dynamic" if name in rec["dyn"] else "actor")
            xyz, rot = poses[name]
            offset = m.geom_pos[i]
            if self.names[i] == "mast":
                offset = np.repeat(offset[None], n, axis=0)
                offset[:, 2] = self.mast + np.asarray(rec["mast"])
                local = np.einsum("ijk,ik->ij", rot, offset)
            else:
                local = rot @ offset
            position[i] = xyz + local
            axes[i] = rot @ self.alpha[i]
            center[i] = position[i] + axes[i] @ m.geom_aabb[i, :3]
            extent[i] = np.abs(axes[i]) @ m.geom_aabb[i, 3:]
            lower[i] = (center[i]-extent[i]).min(axis=0)
            upper[i] = (center[i]+extent[i]).max(axis=0)
        return center, extent, lower, upper, position, axes, kind, hidden

    def audit(self, rec):
        m, d = self.model, self.data
        center, extent, lo, hi, pos, rot, kind, hidden = self.tracks(rec)
        out = dict(frames=len(rec["t"]), hz=60, exact_checks=0, closest={}, overlap={}, margin_m=.30)
        out["offstage_frames"] = {name: int(mask.sum()) for name, mask in hidden.items() if mask.any()}
        allowed = {"actor": {"actor", "robot", "static", "dynamic"}, "robot": {"dynamic", "static"}}
        for i in self.kept:
            if kind[i] not in allowed:
                continue
            for j in self.kept[((hi[i]+.30 >= lo[self.kept]) & (lo[i]-.30 <= hi[self.kept])).all(axis=1)]:
                if kind[j] not in allowed[kind[i]] or (kind[j] == kind[i] and j <= i):
                    continue
                group = kind[i] + "/" + kind[j]
                pair = self.names[i] + " / " + self.names[j]
                for k in candidates(center, extent, i, j, .30):
                    if any(kind[g] == "actor" and hidden[self.names[g]][k] for g in (i, j)):
                        continue
                    for g in (i, j):
                        d.geom_xpos[g] = pos[g][k if len(pos[g]) > 1 else 0]
                        d.geom_xmat[g] = rot[g][k if len(rot[g]) > 1 else 0].reshape(9)
                    distance = mj.mj_geomDistance(m, d, int(i), int(j), .30, None)
                    if not np.isfinite(distance):
                        raise ValueError("nonfinite distance")
                    out["exact_checks"] += 1
                    for table, key, threshold in ((out["closest"], group, .30), (out["overlap"], pair, 0.)):
                        if distance < table.get(key, {}).get("distance_m", threshold):
                            table[key] = dict(pair=pair, distance_m=distance, frame=int(k), time_s=rec["t"][k])
        return out


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("clips", nargs="+", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    opt = parser.parse_args()
    replay, audit = None, {}
    if len(set(p.name for p in opt.clips)) != len(opt.clips):
        parser.error("use distinct filenames")
    for path in opt.clips:
        raw = path.read_bytes()
        rec = json.loads(raw)
        replay = replay or CollisionReplay(rec["info"]["mission"])
        report = replay.audit(rec)
        report["sha256"] = hashlib.sha256(raw).hexdigest()
        audit[path.name] = report
        print(path.name, report, flush=True)
        opt.out.write_text(json.dumps(audit, indent=2, allow_nan=False))
    sys.exit(int(any(r["overlap"] for r in audit.values())))
