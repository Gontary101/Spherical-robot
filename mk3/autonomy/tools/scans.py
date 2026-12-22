"""Raw LiDAR and IMU data from a drive recorded by drive.py: every point has its own time and is cast from where the sensor was at that moment.
    scans.py <drive.npz> <folder> [--cores n] [--from s] [--to s] [--noise 1.0] [--seed 0]
Writes (nothing of it belongs in git)
    lidar/000000.ply ...   binary PLY, x y z (float, sensor frame, m), time (double, s): 0.1 s per file, about 20 000 rays, those without an echo left out
    lidar_times.txt        start of each frame (s)
    imu.csv                t, gyro x y z (rad/s), specific force x y z (m/s2), 200 Hz, body frame
    truth_lidar.txt        TUM format (t x y z qx qy qz qw): true pose of the LiDAR at the start of each frame. NOT for the odometry
    truth_body.npy         true pose of the body at 500 Hz: t x y z qw qx qy qz
    meta.json              mounting positions, noise, what is modelled and what is not
Frames: body = middle of the axle, x ahead, z up. LiDAR = upside down on the mast: body z of its centre LIDAR_Z, turned half a turn about x. IMU = on the deck, axes
as the body. Clocks agree (in reality: PTP and CAN stamps, some ms).
LiDAR: Livox Mid-360, 200 000 rays per second, 10 revolutions and a bit per second, elevation -7 ... +52 deg (its own frame). The order of the rays is a model (even,
never repeating), not Livox's table: --pattern takes a file .npy (n, 3: time s, azimuth rad, elevation rad), repeated without end.
Noise: range 2 cm, direction 0.15 deg (1 sigma, data sheet), 2 % of the echoes lost, 40 m. No mixed points at edges, no rain, no mirrors or glass.
IMU: Bosch BMI088 (data sheet: gyro 0.014 deg/s/sqrt(Hz), offset up to 1 deg/s; accelerometer 175 ug/sqrt(Hz), offset 20 mg); slow drift of both offsets assumed."""
import argparse, json, math, multiprocessing as mp, os, sys, time
sys.path.insert(0, os.environ.get("AUT", os.path.join(os.path.dirname(os.path.abspath(__file__)), "..")))
import numpy as np
from scipy.spatial.transform import Rotation as Ro, Slerp

FRAME, RATE, SLICES, REACH = 0.1, 200000, 20, 40.0
IMU_AT, IMU_HZ = np.array([0.0, 0.0, -0.0815]), 200                # cad/body.py: on the deck (its top at -86 mm), chip in the middle of the 9 mm high box
SPIN = 10.31                                                       # revolutions per second
W = {}


def setup(drive, seed_noise, noise, pattern):
    import mujoco, play, quarterworld as Q, simworld
    z = dict(np.load(drive))
    P = play.Play("daily_round", True, int(z["seed"]), verbose=False)
    r, now = P.sim.r, Q.fingerprint(P.w.G, P.w.q)
    if now != str(z["world"]) and mp.current_process()._identity[-1:] in ((), (1,)):
        print(f"WARNING: the drive was made in world {z['world']}, this is {now}: what has been moved since then is seen where it stands now", flush=True)
    r.m.geom_margin[:] = 0
    W.update(z=z, m=r.m, d=r.d, kind=P.sim.kind, mj=mujoco, up=simworld.LIDAR_Z, noise=noise, seed=seed_noise, pattern=pattern and np.load(pattern),
             rot=Slerp(z["t"], Ro.from_quat(z["q"][:, [4, 5, 6, 3]])), nq=z["q"].shape[1])


def pose(t):
    z = W["z"]
    return np.stack([np.interp(t, z["t"], z["q"][:, i]) for i in range(3)], -1), W["rot"](np.clip(t, z["t"][0], z["t"][-1]))


def rays(k):
    """Times and directions (sensor frame) of frame k."""
    n = int(RATE * FRAME)
    i = np.arange(k * n, (k + 1) * n)
    if W["pattern"] is not None:
        a = W["pattern"]
        return a[i % len(a), 0] - a[0, 0] + i // len(a) * (a[-1, 0] + 1 / RATE - a[0, 0]), a[i % len(a), 1], a[i % len(a), 2]
    t = i / RATE
    return t, 2 * math.pi * SPIN * t, np.radians(-7.0 + 59.0 * ((i * 0.6180339887498949) % 1.0))


def frame(a):
    k, folder = a
    z, m, d, mj = W["z"], W["m"], W["d"], W["mj"]
    r = np.random.default_rng((W["seed"], k))
    t, az, el = rays(k)
    n = len(t)
    D = np.stack([np.cos(el) * np.cos(az), np.cos(el) * np.sin(az), np.sin(el)], 1)
    E = D + W["noise"] * math.radians(0.15) * r.normal(size=D.shape)                       # where the beam really goes
    E /= np.linalg.norm(E, axis=1, keepdims=True)
    flip = np.array([1.0, -1.0, -1.0])
    p, R = pose(t)
    o = p + R.apply([0.0, 0.0, W["up"]])
    G = R.apply(E * flip)
    dist, ok = np.zeros(n), np.zeros(n, bool)
    for s in np.array_split(np.arange(n), SLICES):                                         # the scene stands still for 5 ms, the sensor does not
        c = t[s[len(s) // 2]]
        i = min(int(np.searchsorted(z["t"], c)), len(z["t"]) - 1)
        j = min(int(np.searchsorted(z["tt"], c)), len(z["tt"]) - 1)
        d.qpos[:W["nq"]], d.qpos[W["nq"]:], d.mocap_pos[:] = z["q"][i], z["things"][j], z["people"][j]
        mj.mj_kinematics(m, d)
        q, L, g = o[s[len(s) // 2]], np.zeros(len(s)), np.zeros(len(s), np.int32)
        mj.mj_multiRay(m, d, q, np.ascontiguousarray(G[s]).ravel(), np.array([1, 1, 0, 0, 0, 0], np.uint8), 1, -1, g, L, None, len(s), REACH)
        ok[s] = (g >= 0) & (L > 0) & (W["kind"][g] != 3)
        dist[s] = L - ((o[s] - q) * G[s]).sum(1)
    ok &= (dist > 0.1) & (r.random(n) > 0.02)
    dist = dist + W["noise"] * r.normal(0, 0.02, n)
    out = np.empty(int(ok.sum()), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"), ("time", "<f8")])
    X = D[ok] * dist[ok, None]
    out["x"], out["y"], out["z"], out["time"] = *X.T, t[ok]
    with open(os.path.join(folder, "lidar", f"{k:06d}.ply"), "wb") as f:
        f.write((f"ply\nformat binary_little_endian 1.0\nelement vertex {len(out)}\nproperty float x\nproperty float y\nproperty float z\nproperty double time\nend_header\n").encode())
        f.write(out.tobytes())
    return len(out)


def imu(z, seed, noise):
    """Mean turn rate and specific force over each 5 ms."""
    t, R, w = z["t"], Ro.from_quat(z["q"][:, [4, 5, 6, 3]]), z["qd"][:, 3:].astype(float)
    v = z["qd"][:, :3] + R.apply(np.cross(w, IMU_AT))
    a = np.diff(v, axis=0) / np.diff(t)[:, None] + [0, 0, 9.81]
    f = R[1:].inv().apply(a)
    cum = lambda y: np.concatenate([np.zeros((1, 3)), np.cumsum(y * np.diff(t)[:, None], 0)])  # noqa: E731
    ti = np.arange(t[0], t[-1], 1 / IMU_HZ)
    I = [np.stack([np.interp(ti, t, c[:, i]) for i in range(3)], 1) for c in (cum(w[1:]), cum(f))]
    r = np.random.default_rng((seed, 10 ** 6))
    out, bias = [ti[1:]], []
    for y, dens, off, walk in ((I[0], math.radians(0.014), math.radians(1.0), math.radians(0.002)), (I[1], 175e-6 * 9.81, 0.020 * 9.81, 3e-5 * 9.81)):
        b = r.uniform(-off, off, 3)
        n = len(ti) - 1
        out.append(np.diff(y, axis=0) * IMU_HZ + noise * (b + np.cumsum(r.normal(0, walk / math.sqrt(IMU_HZ), (n, 3)), 0) + r.normal(0, dens * math.sqrt(IMU_HZ / 2), (n, 3))))
        bias.append((noise * b).tolist())
    return np.column_stack(out), bias


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("drive"), ap.add_argument("folder")
    for k, v in (("cores", 1), ("from", 0.0), ("to", 1e9), ("noise", 1.0), ("seed", 0)):
        ap.add_argument("--" + k, type=type(v), default=v)
    ap.add_argument("--pattern")
    a = ap.parse_args()
    z = dict(np.load(a.drive))
    os.makedirs(os.path.join(a.folder, "lidar"), exist_ok=True)
    K = range(math.ceil(max(getattr(a, "from"), z["t"][0]) / FRAME), int(min(a.to, z["t"][-1]) / FRAME + 1e-6))
    t0 = time.time()
    with mp.get_context("fork").Pool(a.cores, setup, (a.drive, a.seed, a.noise, a.pattern)) as pool:
        N = pool.map(frame, [(k, a.folder) for k in K], chunksize=8)
    import simworld
    X, bias = imu(z, a.seed, a.noise)
    np.savetxt(os.path.join(a.folder, "imu.csv"), X, "%.6f", ",", header="t,gx,gy,gz,ax,ay,az", comments="")
    ts = np.array([k * FRAME for k in K])
    R = Slerp(z["t"], Ro.from_quat(z["q"][:, [4, 5, 6, 3]]))(np.maximum(ts, z["t"][0]))
    p = np.stack([np.interp(ts, z["t"], z["q"][:, i]) for i in range(3)], 1) + R.apply([0, 0, simworld.LIDAR_Z])
    np.savetxt(os.path.join(a.folder, "truth_lidar.txt"), np.column_stack([ts, p, (R * Ro.from_euler("x", math.pi)).as_quat()]), "%.6f")
    np.savetxt(os.path.join(a.folder, "lidar_times.txt"), ts, "%.6f")
    np.save(os.path.join(a.folder, "truth_body.npy"), np.column_stack([z["t"], z["q"][:, :7]]))
    json.dump(dict(frame_s=FRAME, rays_per_frame=int(RATE * FRAME), frames=len(ts), points_mean=float(np.mean(N)), T_body_lidar=dict(xyz=[0, 0, simworld.LIDAR_Z], rpy_deg=[180, 0, 0]),
                   T_body_imu=dict(xyz=IMU_AT.tolist(), rpy_deg=[0, 0, 0]), noise_scale=a.noise, seed=a.seed, true_imu_offsets=dict(gyro=bias[0], acc=bias[1]), drive=os.path.basename(a.drive),
                   world=str(z["world"]), pattern=a.pattern or "model", about=__doc__), open(os.path.join(a.folder, "meta.json"), "w"), indent=1)
    print(f"{len(ts)} frames, {np.mean(N):.0f} points each, {time.time() - t0:.0f} s on {a.cores} cores")


if __name__ == "__main__":
    main()
