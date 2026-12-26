"""Landing check for the belt and its two compliant interfaces. See BELT.md.

    python3 mk3/cad/calc_belt.py
    python3 mk3/cad/calc_belt.py --mesh 8 --case stiff

A quadratic solid with three supported bores. The removable camera has
six independent coordinates, two screws and four distributed silicone beds.
The second distributed joint goes to the fixed arm stator on the same plate.
Units are N, mm and MPa. No change to the original landing acceleration sweep.
"""
import argparse
import json
import re
import sys

import numpy as np
from pypardiso import PyPardisoSolver
from scipy import sparse
from scipy.spatial import ConvexHull, cKDTree

import belt_support as S
import body as B
import calc_modules as C
import iface as I

ROWS = []
CASES = {
    # Installed effective normal modulus and measured bond thickness, then M3 N/mm.
    'nominal': (12., 2.3, 1.6, .25, 2000.),
    'soft': (S.PU_E[0], S.PU_T[1], S.CAM_E[0], S.CAM_T[1], 1000.),
    'stiff': (S.PU_E[1], S.PU_T[0], S.CAM_E[1], S.CAM_T[0], 5000.),
}


def group(name, P, J, mp):
    parts, screws, f0, zeta, _ = C.HUNG[name]
    members = [n for n, p in P.items() if (re.fullmatch(parts, n) or f'@{p.body}' in parts.split('|')) and p.kind != 'fastener']
    by = [j for j in J if re.fullmatch(screws, j.name)]
    if name.startswith('belt panel '):
        members.extend(n for n in S.extras(P, name[-1]) if n not in members)
    mass = C.combine([mp[n] for n in members])
    heavy = P[max(members, key=lambda n: mp[n]['mass'])]
    loads = C.at_worst(C.lump_of(heavy, heavy.shape.Center()), mass, f0, zeta)
    axes = np.array([C.unit(j.n).toTuple() for j in by])
    can = np.array([C.screw_can(j, P) for j in by])
    return mass, loads, members, np.array([j.seat for j in by]), axes, can


def carrier(side, P, J, mp):
    mass, V, _, p, axes, can = group(f'arm {side} with its drive', P, J, mp)
    c = np.array(mass['com_mm'])
    A, B0 = S.screw_map(p-c, axes, 1.)
    f = B0@np.linalg.solve(A, np.eye(6)[:, :3])@(V.T*mass['mass']*C.G)
    use = S.screw_use(f.transpose(0, 2, 1), axes, can)[2]
    return S.carrier(c, p-c, axes, can, use)


def tributary(w, a, b, lo, hi, step=.25):
    """Positive control areas by closest surface node, on the *installed* rectangle."""
    ids = np.flatnonzero(w)
    uv = np.column_stack((a[ids], b[ids]))
    grid = [np.linspace(l, u, int(np.ceil((u-l)/step))+1) for l, u in zip(lo, hi)]
    centres = [(v[1:]+v[:-1])/2 for v in grid]
    q = np.stack(np.meshgrid(*centres), axis=-1).reshape(-1, 2)
    if len(ids) < 6:
        raise ValueError('unresolved interface')
    dist, ix = cKDTree(uv).query(q)
    if dist.max() > 3.:
        raise ValueError(f'interface point {dist.max():.2f} mm from its nearest node. Refine the mesh')
    counts = np.bincount(ix, minlength=len(ids))
    return ids, counts/counts.sum()*np.prod(np.subtract(hi, lo))


def block(n, ids, b):
    rows = 3*ids[:, None]+np.arange(3)
    return sparse.coo_matrix((b.ravel(), (np.repeat(rows, 3, axis=1).ravel(),
                                          np.tile(rows, (1, 3)).ravel())), shape=(3*n, 3*n)).tocsr()


def mesh_panel(shell, holes, size):
    """Run the same volume and load checks on every refinement."""
    a, r, _ = B.CAM
    ca, sa = np.cos(np.radians(a)), np.sin(np.radians(a))
    local = size/10.
    fine = [((x, -54.8, z), 2.6*local) for x, _, z in holes]
    fine.extend([((B.S.PIVOT_X+x, 26., z), 2.8*local)
                 for x, z in (B.pxz(64., a) for a in range(-80, 81, 20))])
    for h in (B.H_CAM-24., B.H_CAM+24.):
        for y in (-12.75, 12.75):
            fine.append((((r+10)*ca-h*sa, y, (r+10)*sa+h*ca), 2.9*local))
    for h in (B.H_CAM-41., B.H_CAM, B.H_CAM+41.):
        for y in (-12.75, 12.75):
            fine.append((((r+10)*ca-h*sa, y, (r+10)*sa+h*ca), 2.6*local))
    for z in (0., 17.):
        fine.extend([((285., y, z), 2.9*local) for y in (-16.65, 16.65)])
    fixes = [lambda x, y, z, a=a, b=b: (np.hypot(x-a, z-b)<3.) & (y < -51.99) for a, _, b in holes]
    held = lambda *xyz: np.logical_or.reduce([f(*xyz) for f in fixes])
    s = C.Solid({'panel': (shell, 'pa12fr')}, held, size, fine, block=4000)
    if any(f(*s.X.T).sum() < 20 for f in fixes):
        raise ValueError('undersampled fastener support')
    return s, fixes


class Panel:
    def __init__(self, P, J, mp, side, size):
        self.side = side
        self.turn = turn = np.array([1., 1., 1.]) if side == 'F' else np.array([-1., -1., 1.])
        m, V, names, holes, self.axes, self.can = group('belt panel '+side, P, J, mp)
        self.arm = carrier(side, P, J, mp)
        self.m3 = [C.screw_can(next(j for j in J if j.name == f'camera_screw_{side}{i}'), P) for i in (1, 0)]
        shell = P[f'belt_panel_{side}'].shape
        seat = P[f'arm_saddle_{side}'].shape
        pads = [P[f'camera_bed{i}_{side}'].shape for i in range(4)]
        self.check_geometry(P, shell, seat, pads)
        if side == 'R':
            shell = B.c2(shell)
        self.V = (V[ConvexHull(V).vertices]*turn).T
        self.m = m
        self.s, self.fixes = mesh_panel(shell, holes*turn, size)
        self.X = X = self.s.X
        x, y, z = X.T
        self.x, self.y, self.z = x, y, z
        self.radius = np.hypot(x-B.S.PIVOT_X, z)
        self.angle = np.degrees(np.arctan2(z, x-B.S.PIVOT_X))
        a, r, _ = B.CAM
        self.ca, self.sa = ca, sa = np.cos(np.radians(a)), np.sin(np.radians(a))
        self.u, self.h = x*ca+z*sa-r, -x*sa+z*ca-B.H_CAM
        self.mass_load({n: mp[n] for n in names})
        print(side, 'mass g', round(m['mass']*1e3, 4), 'mesh', size, 'nodes', len(X),
              'elements', len(self.s.T), 'loads', len(V), 'hull', self.V.shape[1], flush=True)

    def check_geometry(self, P, shell, seat, pads):
        """Refuse a missing or mislocated load path, including any intruding material."""
        motor = P['arm_act_'+self.side].shape
        camera = P['camera_'+self.side].shape
        for pad, first, second in [(seat, motor, shell)] + [(s, camera, shell) for s in pads]:
            if not pad.isValid() or len(pad.Solids()) != 1:
                raise ValueError('invalid adhesive')
            for fixture in (first, second):
                if pad.distance(fixture) > 1e-5 or sum(abs(v.Volume()) for v in pad.intersect(fixture).Solids()) > .001:
                    raise ValueError('adhesive not seated')
        expected = [I.belt_sector(1, True), *B.camera_beds()]
        for actual, nominal in zip([seat, *pads], expected):
            if self.side == 'R':
                nominal = B.c2(nominal)
            if abs(actual.Volume()-nominal.Volume()) > .001 or actual.cut(nominal).Volume() > .001:
                raise ValueError('interface has moved')
        if shell.distance(motor) < 2.299:
            raise ValueError('insufficient case clearance')
        for side in (-1, 1):
            if min(seat.distance(o) for o in I.arm_sweep(side)) < 3.599:
                raise ValueError('arm sweep reaches the adhesive')

    def mass_load(self, masses):
        """Positive HRZ lumping. Each accessory preserves its resultant and first moment."""
        X, side = self.X, self.side
        x, y, z = X.T
        f = np.zeros((len(X), 3, 3))
        T = self.s.el['panel']
        w = np.zeros(len(X))
        vol = C.D.volumes(X, T)
        np.add.at(w, T[:, :4], vol[:, None]*3.)
        np.add.at(w, T[:, 4:], vol[:, None]*16.)
        f += w[:, None, None]/w.sum()*masses.pop('belt_panel_'+side)['mass']*np.eye(3)
        def support(names, mask):
            v = C.combine([masses.pop(n) for n in names])
            i = np.flatnonzero(mask)
            if len(i) < 6:
                raise ValueError(f'accessory seat missing for {names}')
            m = S.points(X[i]-np.array(v['com_mm'])*self.turn).reshape(-1, 6)
            G = m@np.linalg.solve(m.T@m, np.eye(6)[:, :3])
            f[i] += G.reshape(-1, 3, 3)*v['mass']
        r = np.hypot(x, z)
        phi = np.degrees(np.arctan2(z, x))
        support(['speaker_'+side], (np.hypot(x-212, z-94)<27.7)&(y>27.5))
        support(['power_button' if side=='F' else 'charge_socket'], (abs(phi-20.5)<3.7)&(r>278)&(abs(y)<15.2))
        support(['cam_window_'+side], (r>282)&(abs(y)<18)&(z<23)&(z>-84))
        for i, yy in enumerate((-21, 21)):
            support([f'light_pcb_{side}{i}', f'light_lens_{side}{i}'], (abs(y-yy)<6.5)&(z>40)&(z<137)&(r>270))
        for i, fix in enumerate(self.fixes):
            support([f'panel_bush{i}_{side}', f'panel_screw_{side}{i}_insert'], fix(x, y, z))
        if side == 'R':
            for n, a, b, c, d in [('lte_ant', -14, 2, -46, -31), ('wifi_ant0', -14, -7, -30, -18), ('wifi_ant1', -4, 3, -30, -18)]:
                support([n], (phi>=a)&(phi<=b)&(y>=c)&(y<=d)&(r>284))
        self.seat_mass = masses.pop('arm_saddle_'+side)['mass']
        self.bed_mass = [masses.pop(f'camera_bed{i}_{side}')['mass'] for i in range(4)]
        cam = C.combine([masses.pop(n) for n in (f'camera_{side}', f'camera_front_{side}', f'cam_plug_{side}',
                                                f'camera_screw_{side}0', f'camera_screw_{side}1')])
        if masses:
            raise ValueError(f'unloaded belt parts {list(masses)}')
        self.cam = np.asarray(cam['com_mm'])*self.turn
        self.cam_mass = cam['mass']
        self.f = f

    def interfaces(self, case):
        e, t, e_cam, t_cam, screw = CASES[case]
        y, u, h = self.y, self.u, self.h
        a = np.radians(self.angle)*S.R_CASE
        length = S.R_CASE*np.radians(S.HALF)
        land = (abs(self.angle)<=S.HALF)&(abs(self.radius-S.R_LAND)<.12)&(y>=S.START)&(y<=S.END)
        i, area = tributary(land, a, y, [-length, S.START], [length, S.END])
        normal = np.column_stack((self.x[i]-B.S.PIVOT_X, 0*y[i], self.z[i]))/self.radius[i, None]
        out = [(i, area, normal, S.modulus(normal, e/t))]
        low, high = B.BED_U
        for sign in (-1, 1):
            yy = sign*(12.5+B.BED_T)
            for end in (-1, 1):
                h0, h1 = sorted(end*x for x in B.BED_H)
                wall = (abs(y-yy)<.04)&(u>=low)&(u<=high)&(h>=h0)&(h<=h1)
                i, area = tributary(wall, u, h, [low, h0], [high, h1])
                normal = np.tile([0., sign, 0.], (len(i), 1))
                out.append((i, area, normal, S.modulus(normal, e_cam/t_cam)))
        for centre in (-22.5, 22.5):
            i = np.flatnonzero((u<-.001)&(u>-2.25)&(np.hypot(h-centre, y)<4.))
            if len(i) < 20:
                raise ValueError('undersampled camera attachment')
            normal = np.tile([self.ca, 0., self.sa], (len(i), 1))
            out.append((i, np.ones(len(i))/len(i), normal, S.modulus(normal, screw)))
        return out

    def solve(self, interfaces):
        """Assemble local spring blocks and a six-DOF camera. Solve 3 independent 1 g loads."""
        s, X = self.s, self.X
        K = sparse.csr_matrix((3*len(X),)*2)
        W = np.zeros((len(X), 3, 6))
        G = np.zeros((6, 6))
        loads = self.f.copy()
        for j, (i, area, n, D) in enumerate(interfaces):
            if j < 5:
                mass = self.seat_mass if j == 0 else self.bed_mass[j-1]
                loads[i] += area[:, None, None]/area.sum()*mass*np.eye(3)
            H = D*area[:, None, None]
            K += block(len(X), i, H)
            if j:
                M = S.points(X[i]-self.cam)
                W[i] -= H@M
                G += np.einsum('eji,ejk->ik', M, H@M)
        top = s.K + sparse.triu(K[s.free][:, s.free], format='csr')
        full = sparse.bmat([[top, sparse.csr_matrix(W.reshape(-1, 6)[s.free])],
                            [None, sparse.csr_matrix(np.triu(G))]], format='csr')
        if not np.allclose(loads.sum(0)+self.cam_mass*np.eye(3), self.m['mass']*np.eye(3), atol=1e-10):
            raise ValueError('failed mass balance')
        rhs = np.vstack((loads.reshape(-1, 3)[s.free], self.cam_mass*np.eye(6, 3)))*C.G
        a = PyPardisoSolver(mtype=2)
        try:
            u = a.solve(full, np.asfortranarray(rhs))
        finally:
            a.free_memory(everything=True)
        s.U = np.zeros_like(loads)
        s.U.reshape(-1, 3)[s.free] = u[:-6]
        self.cam_motion = u[-6:]
        self.loads = loads*C.G

    def stress(self):
        value, case = self.s.stress('panel', self.V, samples=300000)
        i = value.argmax()
        pos = self.X[self.s.T[i]].mean(0)
        return float(value[i]), (pos*self.turn).tolist(), (self.V[:, case[i]]*self.turn).tolist()

    def reactions(self, interfaces):
        """Torques go through the case to the existing ten bolts. No lateral friction credit."""
        s, X, V = self.s, self.X, self.V
        pull_use, pad, screws, max_n, max_s = 0., 0., [], [], []
        use_m3 = 0.
        R = np.stack([s.reaction(f, np.eye(3))-self.loads[f(*X.T)].sum(0) for f in self.fixes])
        use = S.screw_use((R@(-V)).transpose(0, 2, 1)*self.turn, self.axes, self.can)[2]
        for j, (i, area, n, D) in enumerate(interfaces):
            du = s.U[i].copy()
            if j:
                du -= S.points(X[i]-self.cam)@self.cam_motion
            tr = D@du
            force = tr*area[:, None, None]
            if j == 0:
                centre = np.array(self.m['com_mm'])
                w = np.einsum('eji,ejk->ik', S.points(X[i]*self.turn-centre), force*self.turn[None, :, None])
                combined = S.combined(self.arm, centre, w@V)
                if not np.allclose(R.sum(0)-force.sum(0), -self.m['mass']*C.G*np.eye(3), atol=1e-6):
                    raise ValueError('force imbalance on supports')
                peak = np.linalg.norm(w[:3]@V, axis=0).max()
            if j >= 5:
                total = force.sum(0)@V
                screws.append(np.linalg.norm(total, axis=0).max())
                axial = n[0]@total
                transverse = np.linalg.norm(total-n[0, :, None]*axial, axis=0)
                use_m3 = max(use_m3, S.interaction(axial, transverse, self.m3[j-5]).max())
                continue
            t = tr@V
            normal = np.einsum('ij,ijk->ik', n, t)
            shear = np.linalg.norm(t-n[:, :, None]*normal[:, None, :], axis=1)
            max_n.append(np.abs(normal).max())
            max_s.append(shear.max())
            if j == 0:
                pull_use = S.interaction(normal, shear, S.PU_ALLOW).max()
            else:
                pad = max(pad, S.interaction(normal, shear, S.CAM_ALLOW).max())
        return {'camera_M3_sf': 1/use_m3, 'insert_sf': 1/use.max(), 'motor_sf': 1/combined, 'pu_sf': 1/pull_use, 'silicone_sf': 1/pad,
                    'contact_normal_MPa': max_n, 'contact_shear_MPa': max_s, 'saddle_N': peak, 'camera_M3_N': screws}

    def motion(self):
        """A projection on the initial normal bounds approach to a cylinder from above."""
        V = self.V
        cam_pts = np.array([(u*self.ca-h*self.sa, y, u*self.sa+h*self.ca)
                            for u in (B.CAM[1], B.CAM[1]+25.05)
                            for h in np.linspace(B.H_CAM-45., B.H_CAM+45., 181)
                            for y in (-12.5, 12.5)])
        n = cam_pts-np.array([B.S.PIVOT_X, 0., 0.])
        n[:, 1] = 0.
        d = np.linalg.norm(n, axis=1)
        coeff = np.einsum('ij,ijk->ik', n/d[:, None], S.points(cam_pts-self.cam)@self.cam_motion)
        kernel_gap = d-S.R_CASE
        closure = 5*np.linalg.norm(coeff, axis=1)
        i = np.argmin(kernel_gap-closure)
        local = self.s.U
        n = np.column_stack((self.x-B.S.PIVOT_X, 0*self.x, self.z))/self.radius[:, None]
        coeff_pa = np.einsum('ij,ijk->ik', n, local)
        pa = self.radius-S.R_CASE+(coeff_pa@V).min(axis=1)
        near = (self.y > -20.) & (self.y < 34.1)
        mask = (abs(abs(self.y)-12.75)<.05)&(abs(self.h)<45.3)&(self.u>0)&(self.u<25.1)
        relative = local[mask]-S.points(self.X[mask]-self.cam)@self.cam_motion
        side = (np.sign(self.y[mask, None])*(relative[:, 1]@V)).min()
        tip_y = (self.y + (local[:, 1]@V).max(axis=1)).max()
        return {'camera_5g_mm': closure[i], 'housing_mm': (kernel_gap+(coeff@V).min(axis=1)).min(),
                    'camera_side_mm': S.CAM_T[0]+side, 'shell_mm': pa[near].min(), 'arm_strip_mm': I.S.ARM_Y[0]-tip_y}

    def check(self, case):
        interfaces = self.interfaces(case)
        self.solve(interfaces)
        peak, point, load = self.stress()
        result = dict(side=self.side, case=case, PA12_MPa=peak, PA12_sf=C.MAT['pa12fr'][2]/peak,
                      peak_mm=point, load_g=load, **self.reactions(interfaces), **self.motion())
        if not all(np.isfinite(v).all() for k,v in result.items() if k not in ('side','case')):
            raise ValueError('nonfinite result')
        result['holds'] = bool(min(v for k,v in result.items() if k.endswith('_sf'))>=1.15
                               and result['camera_5g_mm']<=.2 and result['housing_mm']>1.25
                               and min(result[k] for k in ('camera_side_mm', 'shell_mm', 'arm_strip_mm'))>0.)
        for key, factor in result.items():
            if key.endswith('_sf'):
                ROWS.append((f'LC-M {case}', f'belt {self.side}', key[:-3], 1/factor, 1., 'fraction', factor, 1.15))
        ROWS.append((f'LC-M {case}', f'belt {self.side}', 'camera compliance at 5 g', result['camera_5g_mm'], .2, 'mm', .2/result['camera_5g_mm'], 1.))
        ROWS.append((f'LC-M {case}', f'belt {self.side}', 'housing over tolerance stack', 1.25, result['housing_mm'], 'mm', result['housing_mm']/1.25, 1.))
        print(json.dumps(result, allow_nan=False, sort_keys=True), flush=True)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mesh', type=float, default=10.)
    parser.add_argument('--case', choices=[*CASES, 'all'], default='nominal')
    parser.add_argument('--side', choices=['F', 'R', 'both'], default='both')
    args = parser.parse_args()
    if not 0 < args.mesh <= 10.:
        parser.error('mesh must be positive and no coarser than 10 mm')
    P, J, mp = C.robot()
    holds = True
    for side in ('FR' if args.side == 'both' else args.side):
        model = Panel(P, J, mp, side, args.mesh)
        for case in (CASES if args.case == 'all' else [args.case]):
            holds &= model.check(case)['holds']
        del model
    print('BELTS HOLD' if holds else 'BELOW REQUIRED BELT MARGINS')
    return int(not holds)


if __name__ == '__main__':
    sys.exit(main())
