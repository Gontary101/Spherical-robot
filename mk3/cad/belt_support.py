"""Fixed belt supports. Units are mm, N, MPa. Qualification assumptions in BELT.md."""
import math
from itertools import product

import numpy as np
from scipy.spatial import ConvexHull

import iface as I

# Effective constrained moduli, verified on cured joints rather than bulk rubber.
# These are procurement and test requirements. No vendor data is assumed.
PU_E = (10., 14.)
PU_T = (2.0, 2.6)
PU_ALLOW = (3., 2.)                 # normal and shear, including the substrates
CAM_E = (1.3, 1.9)
CAM_T = (.20, .30)
CAM_ALLOW = (1.6, 1.)
POISSON = .475
# Leave the cord and menisci out of the reacting area. Keep all their mass.
HALF = I.BELT_HALF - 2.
START, END = I.BELT_Y[0] + .6, I.BELT_Y[1] - .6
R_CASE, R_LAND, _ = I.BELT_RADII


def modulus(normals, through):
    """Normal and two shear springs per mm². No frictional force."""
    n = np.asarray(normals)
    shear = through/(2*(1+POISSON))
    return shear*np.eye(3) + (through-shear)*n[..., :, None]*n[..., None, :]


def interaction(normal, shear, limits):
    return np.abs(normal)/limits[0] + shear/limits[1]


def points(p):
    """Stack of 3 x 6 rigid velocity maps about the reference point."""
    X = np.tile(np.eye(3, 6), (len(p), 1, 1))
    X[:, 0, 4], X[:, 1, 5], X[:, 2, 3] = p[:, 2], p[:, 0], p[:, 1]
    X[:, 0, 5], X[:, 1, 3], X[:, 2, 4] = -p[:, 1], -p[:, 2], -p[:, 0]
    return X


def seat(side, count=64):
    """Two-point Gauss in y. Integrate on the smaller, case-side area."""
    a = np.radians(HALF)
    theta = np.tile(np.linspace(-a+a/count, a-a/count, count), 2)
    y = (END+START)/2 + np.repeat([-1., 1.], count)*(END-START)/(2*math.sqrt(3))
    n = np.column_stack((np.cos(theta), 0*y, np.sin(theta)))
    pos = n*R_LAND + np.column_stack((np.full_like(y, I.S.PIVOT_X), y, np.full_like(y, I.S.PIVOT_Z)))
    turn = np.array([1., 1., 1.]) if side == 'F' else np.array([-1., -1., 1.])
    return pos*turn, n*turn, 2*a*(END-START)*R_CASE/len(theta)


def screw_map(r, axes, k):
    """Same axial/transverse ratio and rotational regularization as calc_modules."""
    X = points(r)
    axial = np.broadcast_to(np.array(k, float), (len(X),))
    B = ((.6*axes[:, :, None]*axes[:, None, :] + .4*np.eye(3))*axial[:, None, None]) @ X
    A = np.einsum('eji,ejk->ik', X, B) + np.diag([0.]*3 + [1.e-3*axial.mean()]*3)
    return A, B


def rigid(side, centre, r, axes, k, stiffness, count=64):
    """Screw shares, PU stress, and the complete case wrench about the belt COM per applied force."""
    p, normals, area = seat(side, count)
    Y = points(p-centre)
    A, B = screw_map(r, axes, k)
    H = modulus(normals, stiffness) @ Y
    S = area*np.einsum('eji,ejk->ik', Y, H)
    U = np.linalg.solve(A+S, np.eye(6)[:, :3])
    return B@U, H@U, S@U, normals


def screw_use(force, axes, can):
    """screws x loads x xyz. Sum of tensile and transverse force fractions."""
    ax = np.einsum('svi,si->sv', force, axes)
    pull = np.maximum(-ax, 0)
    side = np.linalg.norm(force-ax[..., None]*axes[:, None], axis=2)
    use = pull/can[:, :1] + side/can[:, 1:]
    return pull, side, use


def carrier(c, r, axes, can, own_use):
    """Ten RS04 screws. Additional loading may align with their own worst landing."""
    if len(axes) != 10:
        raise ValueError('the fixed RS04 needs all ten mounting screws')
    A, B = screw_map(r, axes, 1.)
    return (c, B@np.linalg.inv(A), axes, can, own_use.max(axis=1))


def combined(arm, origin, wrench):
    """Independent load directions and landing instants, bounded by the triangle inequality."""
    c, transfer, axes, can, own = arm
    w = np.array(wrench, copy=True)
    w[3:] += np.cross(np.asarray(origin)-c, w[:3].T).T
    added = (transfer@w).transpose(0, 2, 1)
    return float((own + screw_use(added, axes, can)[2].max(axis=1)).max())


def inserts():
    # Normal stiffness spans the joint in PA12 through a stiff steel-shank limit.
    # Unequal grip lengths of 5.1 and 20.1 mm included at the stiff end.
    return (1000., 5000., 30000., 90000., 150000., (355000., 90000., 90000.), (505000., 130000., 130000.))


def cases(side, c, r, axes, can, loads, arm):
    """Envelope insert, stator and PU utilization over linear support variants."""
    hull = ConvexHull(loads).vertices
    # Each utilization is convex in the applied force. Only the adhesive and
    # independent arm maxima use the hull, the screw table keeps every input.
    critical, carrier_use, bond_use = -1., 0., 0.
    for k, e, t in product(inserts(), PU_E, PU_T):
        B, T, W, n = rigid(side, c, r, axes, k, e/t)
        pull, across, used = screw_use((B@loads.T).transpose(0, 2, 1), axes, can)
        if used.max() > critical:
            critical = float(used.max())
            record = pull, across, used, (k, e, t)
        stress = T@loads[hull].T
        normal = np.einsum('ejk,ej->ek', stress, n)
        shear = np.linalg.norm(stress-normal[:, None]*n[:, :, None], axis=1)
        bond_use = max(bond_use, interaction(normal, shear, PU_ALLOW).max())
        carrier_use = max(carrier_use, combined(arm, c, W@loads[hull].T))
    return (*record, carrier_use, bond_use)


def extras(parts, side):
    """Accessories and fixed inserts were missing from the original rigid mass group."""
    if side not in ('F', 'R'):
        raise ValueError(side)
    names = [f'camera_front_{side}', f'cam_window_{side}', f'arm_saddle_{side}']
    names += [f'camera_screw_{side}{i}' for i in range(2)]
    names += [f'panel_screw_{side}{i}_insert' for i in range(3)]
    names += [f'camera_bed{i}_{side}' for i in range(4)]
    if side == 'R':
        names += ['wifi_ant0', 'wifi_ant1', 'lte_ant']
    for name in names:
        if name not in parts:
            raise ValueError(f'missing belt component {name}')
    return names
