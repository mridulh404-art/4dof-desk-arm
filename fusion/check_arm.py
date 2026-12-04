"""Offline fit + collision check for ArmParts.py (no Fusion needed).
Checks, in many poses: printed parts vs each other, and servos/horns vs printed parts.
Touching faces are allowed; real overlap > ~0.05 mm^3 is reported."""
import importlib.util, itertools, sys
import numpy as np

spec = importlib.util.spec_from_file_location('ArmParts', r'G:\PROJECTS\pi\arm4dof\fusion\ArmParts\ArmParts.py')
A = importlib.util.module_from_spec(spec); spec.loader.exec_module(A)
EPS = 0.04


def inside(shape, X, Y, Z):
    k, a = shape
    if k == 'box':
        x0, x1, y0, y1, z0, z1 = a
        return (X > x0 + EPS) & (X < x1 - EPS) & (Y > y0 + EPS) & (Y < y1 - EPS) & (Z > z0 + EPS) & (Z < z1 - EPS)
    if k == 'obox':
        ce, u, v, lu, lv, lw = a
        u = np.array(u, float); v = np.array(v, float); w = np.cross(u, v)
        d = np.stack([X - ce[0], Y - ce[1], Z - ce[2]], -1)
        return ((np.abs(d @ u) < lu / 2 - EPS) & (np.abs(d @ v) < lv / 2 - EPS) & (np.abs(d @ w) < lw / 2 - EPS))
    p1, p2, r = a
    p1 = np.array(p1, float); p2 = np.array(p2, float); ax = p2 - p1; Lz = np.linalg.norm(ax); u = ax / Lz
    dx, dy, dz = X - p1[0], Y - p1[1], Z - p1[2]
    t = dx * u[0] + dy * u[1] + dz * u[2]
    r2 = dx * dx + dy * dy + dz * dz - t * t
    return (t > EPS) & (t < Lz - EPS) & (r2 < (r - EPS) ** 2)


def ops_inside(ops, X, Y, Z):
    m = None
    for sg, s in ops:
        v = inside(s, X, Y, Z)
        m = v if m is None else (m | v if sg > 0 else m & ~v)
    return m


def shape_corners(s):
    k, a = s
    if k == 'box':
        x0, x1, y0, y1, z0, z1 = a
    elif k == 'obox':
        ce, u, v, lu, lv, lw = a
        rr = 0.5 * np.sqrt(lu * lu + lv * lv + lw * lw)
        x0, x1, y0, y1, z0, z1 = ce[0] - rr, ce[0] + rr, ce[1] - rr, ce[1] + rr, ce[2] - rr, ce[2] + rr
    else:
        p1, p2, r = a
        lo = np.minimum(p1, p2) - r; hi = np.maximum(p1, p2) + r
        x0, y0, z0 = lo; x1, y1, z1 = hi
    return np.array([[x, y, z] for x in (x0, x1) for y in (y0, y1) for z in (z0, z1)])


class Obj:
    def __init__(self, name, ops, M):
        self.name, self.ops = name, ops
        self.M = np.array(M, float); self.Mi = np.linalg.inv(self.M)
        pts = np.vstack([shape_corners(s) for sg, s in ops if sg > 0])
        w = (self.M[:3, :3] @ pts.T).T + self.M[:3, 3]
        self.lo, self.hi = w.min(0), w.max(0)

    def contains(self, P):
        L = (self.Mi[:3, :3] @ P.T).T + self.Mi[:3, 3]
        return ops_inside(self.ops, L[:, 0], L[:, 1], L[:, 2])


def overlap(a, b, step=0.6):
    lo = np.maximum(a.lo, b.lo); hi = np.minimum(a.hi, b.hi)
    if np.any(hi - lo <= 2 * EPS):
        return 0.0, None
    g = [np.arange(lo[i] + step / 2, hi[i], step) for i in range(3)]
    if any(len(x) == 0 for x in g):
        return 0.0, None
    X, Y, Z = np.meshgrid(*g, indexing='ij')
    P = np.c_[X.ravel(), Y.ravel(), Z.ravel()]
    tot, where = 0.0, None
    for i in range(0, len(P), 400000):
        c = P[i:i + 400000]
        m = a.contains(c) & b.contains(c)
        n = int(m.sum())
        if n:
            tot += n * step ** 3
            if where is None:
                where = c[m].mean(0)
    return tot, where


def objects(L, parts, q, grip):
    F = A.frames(L, q, grip)
    objs = [Obj(n, ops, F[n]) for n, rgb, ops, rot in parts if n != 'Test Cube']
    sv, horns = A.servos(L)
    for i, (holder, shapes) in enumerate(sv):
        objs.append(Obj('servo@' + holder, [(+1, s) for s in shapes], F[holder]))
    for child, shapes in horns:
        objs.append(Obj('horn@' + child, [(+1, s) for s in shapes], F[child]))
    return objs


ALLOWED = {frozenset(p) for p in [
    # a horn is screwed into its own child part and sits on its own servo's spline
    ('horn@Turntable', 'servo@Base'), ('horn@Upper Arm', 'servo@Turntable'), ('horn@Forearm', 'servo@Upper Arm'),
    ('horn@Hand', 'servo@Forearm'), ('horn@Pinion', 'servo@Hand')]}


def check(q, grip=12.5, label='', only=None):
    L, parts = A.all_parts()
    objs = objects(L, parts, q, grip)
    if only:
        objs = [o for o in objs if o.name in only]
    bad = []
    for a, b in itertools.combinations(objs, 2):
        if frozenset((a.name, b.name)) in ALLOWED:
            continue
        v, w = overlap(a, b, 0.25 if only else 0.6)
        if v > 0.05:
            bad.append((a.name, b.name, v, w))
    tag = 'q=[%5.0f %5.0f %5.0f %5.0f] grip %4.1f' % (*q, grip)
    print('%-12s %s : %s' % (label, tag, 'CLEAR' if not bad else '%d COLLISIONS' % len(bad)), flush=True)
    for a, b, v, w in bad:
        print('      %-18s x %-18s %8.1f mm3 near (%.0f, %.0f, %.0f)' % (a, b, v, *w), flush=True)
    return not bad


if __name__ == '__main__':
    L = A.layout()
    print('Y stack (mm): hand %.1f..%.1f  forearm %.1f..%.1f  upper arm %.1f..%.1f  holder %.1f..%.1f' % (
        L['hand_y0'], L['hand_y1'], L['fa_y0'], L['fa_y1'], L['ua_y0'], L['ua_y1'], L['hold_y0'], L['hold_y1']))
    print('servo bottoms: shoulder y=%.1f  elbow y=%.1f  wrist y=%.1f   turntable z %.1f..%.1f  base wall top %.1f' % (
        L['sh_bot'], L['elbow_bot'], L['wrist_bot'], L['tt_z0'], L['tt_z1'], L['wall_top']), flush=True)
    ok = True
    # 1) gripper alone through its whole stroke (gear mesh, racks, fingers, guides, servo)
    grip_objs = ['Hand', 'Gripper Cover', 'Pinion', 'Rack Left', 'Rack Right', 'servo@Hand', 'horn@Pinion']
    lo, hi = A.P['GRIP_MIN'], A.P['GRIP_MAX']
    for k in range(13):
        h = lo + (hi - lo) * k / 12
        ok &= check((0, 0, 0, 0), h, 'gripper', grip_objs)
    # 2) whole arm in many poses
    poses = [('assembled', A.POSE['q'], 12.5), ('home', (0, 90, -90, 0), 20),
             ('above A', (23.6, 44.2, -50.4, -83.8), 20), ('at A', (23.6, 31.5, -63.2, -58.4), 12.5),
             ('above B', (-63.4, 41.1, -44.9, -86.2), 12.5), ('at B', (-63.4, 29.3, -58.5, -60.8), 20),
             ('stretched', (0, 0, 0, 0), 5), ('up', (0, 90, 0, 0), 20), ('wrist +90', (0, 60, -60, 90), 20),
             ('wrist -90', (0, 60, -60, -90), 20), ('elbow -130', (0, 120, -130, 0), 5), ('far down', (0, 20, -30, -80), 12.5)]
    for n, q, g in poses:
        ok &= check(q, g, n)
    print('\nRESULT:', 'ALL CLEAR' if ok else 'PROBLEMS FOUND', flush=True)
