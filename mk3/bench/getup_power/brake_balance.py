"""Measure longitudinal impulse and pitch momentum on a second integration.

The wheel axle runs towards world +Y. Pitch is measured about fixed world -X.
The moment reference follows the axle's ground projection. At each step
MuJoCo's d.xpos, d.cvel and contact wrenches describe the pre-step geometry.
Run the original rolling audit and the closed-loop voltage replay separately.
"""
import argparse
import json
from pathlib import Path
import sys

import mujoco as mj
import numpy as np


def checks(mk3, run, output):
    sys.path.insert(0, str(mk3 / "bench/rolling"))
    import take
    import envelope

    need = take.require
    take.snapshot(run / "candidate")
    rec = json.loads((run / "rolling.json").read_text())["info"]
    checksums = json.loads((run / "checksums.json").read_text())
    need(checksums == {n: take.digest(run/n) for n in ("rolling.json", "raw.npz")}, "changed measurements")
    need(rec["source_sha256"] == take.sources() and checksums["raw.npz"] == rec["raw_sha256"], "changed sources")
    with np.load(run/"raw.npz", allow_pickle=False) as archive:
        z = {k: archive[k] for k in archive.files}
    need(np.array_equal(z["command"], z["applied"]), "torque clipping")
    _, r, _, _, _ = take.scene()
    m, d = r.m, r.d
    b = r.bid["base"]
    shaft = [r.jv[g] for g in take.MOTORS]
    joint = [r.jq[g] for g in take.MOTORS]
    index = {r.gid[g]: i for i, g in enumerate(take.WHEELS + take.TIPS)}
    root = m.body_rootid[m.geom_bodyid] == b
    street = m.geom("street").id
    dofs = m.body_rootid[m.dof_bodyid] == b
    dt = m.opt.timestep
    n = len(z["command"])
    need(dt == 0.002 and n == 26000 and rec["kg"] == r.mass, "setup")
    start = round(take.drive.SLOW/dt)
    planar = np.linalg.norm(z["velocity"][:, :2], axis=1)
    settle = np.flatnonzero(planar >= .02)[-1] + 1
    need(start < settle < n - 500, "incomplete brake")
    end = n - 1
    samples = []
    f = np.empty(6)
    mv = np.empty(m.nv)
    limits = envelope.Limits(take.drive.Driver().drive)
    for i, cmd in enumerate(z["command"]):
        need(np.array_equal(z["position"][i], np.r_[d.qpos[:7], d.qpos[joint]]) and
             np.array_equal(z["velocity"][i], np.r_[d.qvel[:6], d.qvel[shaft]]), "integration")
        u = d.qvel.copy()
        r.apply(cmd)
        r.step()
        need(np.array_equal(cmd, r.tau) and np.array_equal(d.qvel[shaft], z["post_speed"][i]), "actuators")
        need(np.array_equal(take.contacts(r, index, street, root), z["force"][i]), "contact wrench")
        if i < start:
            continue
        need(np.array_equal(d.xpos[b], z["position"][i, :3]), "step indexing")
        mj.mj_subtreeVel(m, d)
        center = d.subtree_com[b]
        origin = np.array([*d.xpos[b, :2], 0.])
        impulse = r.mass*d.subtree_linvel[b]
        # The -X component of cross(r,p) is r_z p_y - r_y p_z.
        h = -d.subtree_angmom[b, 0] + center[2]*impulse[1] - (center[1]-origin[1])*impulse[2]
        gravity = r.mass*9.81*(center[1]-origin[1])
        transport = u[1]*impulse[2]
        moment_arm = roll_couple = 0.
        for j in np.flatnonzero(root[d.contact.geom].any(axis=1)):
            a, c = d.contact.geom[j]
            if d.contact.exclude[j] or d.contact.efc_address[j] < 0:
                continue
            mj.mj_contactForce(m, d, j, f)
            frame = (1 if root[c] else -1)*d.contact.frame[j].reshape(3, 3).T
            force = frame @ f[:3]
            pos = d.contact.pos[j] - origin
            moment_arm += pos[2]*force[1] - pos[1]*force[2]
            roll_couple -= (frame @ f[3:])[0]
        mj.mj_mulM(m, d, mv, u)
        kinetic = .5*(mv[dofs] @ u[dofs])
        potential = center[2]*r.mass*9.81
        # Work by commanded actuators at mid-step relative joint rates.
        work = .5*cmd*(u[shaft]+d.qvel[shaft])
        pitch = r.state()["pitch"]
        _, acc, _ = z["reference"][i]
        speed = float(d.xmat[b].reshape(3, 3)[:2, 0] @ u[:2])/np.cos(pitch)
        margin = limits.margin(pitch, acc, speed)[0]
        samples.append([impulse[1], h, z["force"][i, :, 1].sum(), gravity, transport, moment_arm,
                        roll_couple, kinetic, potential, work[:2].sum(), work[2:].sum(), margin])
    need(not r.refined and not any(w.number for w in d.warning), "integration warnings")
    arr = np.array(samples)
    need(np.isfinite(arr).all(), "invalid balance")

    def interval(stop):
        q = stop-start
        delta = arr[q] - arr[0]
        lo = arr[:q]
        val = lo.sum(axis=0)*dt
        t = q*dt
        return dict(duration_s=t, momentum_change_Ns=delta[0], ground_impulse_Ns=val[2],
                    linear_residual_Ns=delta[0]-val[2], mean_ground_N=val[2]/t,
                    pitch_momentum_change_Nms=delta[1], gravity_Nms=val[3], origin_motion_Nms=val[4],
                    contact_offset_Nms=val[5], rolling_couple_Nms=val[6],
                    angular_residual_Nms=delta[1]-val[3:7].sum(), K_initial_J=arr[0, 7],
                    K_final_J=arr[q, 7], U_change_J=delta[8], wheel_motor_work_J=val[9],
                    arm_motor_work_J=val[10], net_nonmotor_loss_J=val[9:11].sum()-delta[7:9].sum())
    brake = z["reference"][start:, 1] < -.001
    active = slice(start, settle + 1)
    take.write(output, dict(files=checksums, dt_s=dt, command_s=start*dt, settled_s=settle*dt,
        peak_speed_after_mps=planar[start:].max(), phase_min_rad=z["position"][start:, -2:].min(),
        min_steady_margin_Nm=arr[brake, 11].min(), first_peak_s=np.argmax(planar[start:])*dt,
        min_tip_gap_m=z["tip_gap"][start:].min(),
        peak_during_brake_Nm=np.abs(z["applied"][active]).max(axis=0).tolist(),
        sustained_below_20mmps=interval(settle), through_last_sample=interval(end)))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("mk3", type=Path)
    p.add_argument("run", type=Path)
    p.add_argument("output", type=Path)
    a = p.parse_args()
    checks(a.mk3.resolve(), a.run.resolve(), a.output)
