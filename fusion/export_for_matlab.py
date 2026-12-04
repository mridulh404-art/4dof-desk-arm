"""Bring the Fusion STL exports (laid out flat for printing) back into each part's own joint frame,
so MATLAB can assemble them with the real kinematics.

    python export_for_matlab.py

Reads   fusion/exports/<Part>.stl          (written by the ArmParts script in Fusion)
Writes  arm4dof/fusion_model/<Part>.stl    (same mesh, part frame, mm)
        arm4dof/fusion_model/parts.csv     (name, colour, which frame it hangs on)
        arm4dof/fusion_model/layout.csv    (gripper numbers MATLAB needs)
Every converted mesh is checked against the design geometry: its vertices must lie on the part.
"""
import os, struct, importlib.util, csv
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('C', os.path.join(HERE, 'check_arm.py'))
C = importlib.util.module_from_spec(spec); spec.loader.exec_module(C)
A = C.A
SRC = os.path.join(HERE, 'exports')
DST = os.path.join(os.path.dirname(HERE), 'fusion_model')
os.makedirs(DST, exist_ok=True)

DT = np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')])


def read_stl(fn):
    b = open(fn, 'rb').read()
    n = struct.unpack('<I', b[80:84])[0]
    if len(b) != 84 + 50 * n:
        raise ValueError('%s is not a binary STL' % fn)
    return np.frombuffer(b[84:], dtype=DT)['v'].reshape(-1, 3, 3).astype(float)


def write_stl(fn, tri):
    a = np.zeros(len(tri), dtype=DT)
    n = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-12
    a['n'] = n; a['v'] = tri.reshape(-1, 9)
    with open(fn, 'wb') as f:
        f.write(b'fusion part, part frame, mm'.ljust(80, b' '))
        f.write(struct.pack('<I', len(tri))); f.write(a.tobytes())


def true_bbox(ops, step=0.5):
    """bounding box of the solid itself (voxel sample in slabs, so big parts fit in memory)"""
    pts = np.vstack([C.shape_corners(s) for sg, s in ops if sg > 0])
    lo, hi = pts.min(0) - step, pts.max(0) + step
    gx, gy, gz = [np.arange(lo[i], hi[i] + step, step) for i in range(3)]
    mn, mx = np.full(3, np.inf), np.full(3, -np.inf)
    Y, Z = np.meshgrid(gy, gz, indexing='ij'); Y, Z = Y.ravel(), Z.ravel()
    for x in gx:
        ins = C.ops_inside(ops, np.full(Y.shape, x), Y, Z)
        if ins.any():
            P = np.c_[np.full(ins.sum(), x), Y[ins], Z[ins]]
            mn = np.minimum(mn, P.min(0)); mx = np.maximum(mx, P.max(0))
    return mn, mx


NB = np.array([(i, j, k) for i in (-1, 0, 1) for j in (-1, 0, 1) for k in (-1, 0, 1)], float)


def on_design(ops, v, tol=0.35):
    """True where a vertex touches the solid (some point within tol of it is inside)"""
    hit = np.zeros(len(v), bool)
    for o in NB * tol:
        hit |= C.ops_inside(ops, v[:, 0] + o[0], v[:, 1] + o[1], v[:, 2] + o[2])
    return hit


L, parts = A.all_parts()
g = A.grip_layout(L)
rows, ok = [], True
print('%-14s %7s  %-22s %s' % ('part', 'tris', 'size (mm)', 'vertices on the design'))
for name, rgb, ops, rots in parts:
    fn = os.path.join(SRC, name.replace(' ', '_') + '.stl')
    if not os.path.exists(fn):
        print('%-14s MISSING - run ArmParts in Fusion first' % name); ok = False; continue
    tri = read_stl(fn)
    R = np.array(A._rot_matrix(rots), float)[:3, :3]
    v = tri.reshape(-1, 3) @ R            # undo the print rotation (R^-1 = R^T, row vectors)
    lo, hi = true_bbox(ops)
    v = v - v.min(0) + lo                 # undo the layout shift (to within the 0.5 mm sample)
    # fine-tune the shift so the mesh sits exactly on the designed solid
    sub = v[np.linspace(0, len(v) - 1, min(len(v), 1500)).astype(int)]
    best, shift = -1, np.zeros(3)
    for s0 in np.arange(-0.5, 0.51, 0.25):
        for s1 in np.arange(-0.5, 0.51, 0.25):
            for s2 in np.arange(-0.5, 0.51, 0.25):
                o = np.array([s0, s1, s2]); f = on_design(ops, sub + o, 0.15).mean()
                if f > best + 1e-9 or (abs(f - best) < 1e-9 and np.abs(o).sum() < np.abs(shift).sum()):
                    best, shift = f, o
    v = v + shift
    frac = on_design(ops, v).mean()
    size_err = np.abs((v.max(0) - v.min(0)) - (hi - lo)).max()
    good = frac > 0.995 and size_err < 1.2      # voxel bbox is up to one 0.5 mm sample short per side
    ok &= good
    print('%-14s %7d  %-22s %5.1f %%  %s' % (name, len(tri), '%.0f x %.0f x %.0f' % tuple(hi - lo),
                                          100 * frac, 'OK' if good else 'MISMATCH (size err %.2f)' % size_err))
    write_stl(os.path.join(DST, name.replace(' ', '_') + '.stl'), v.reshape(-1, 3, 3))
    rows.append([name, name.replace(' ', '_') + '.stl', *rgb, name])

# bought parts (servos and horns) as simple reference shapes, so MATLAB can check them too
from skimage.measure import marching_cubes


def shapes_mesh(shapes, step=0.5):
    ops = [(+1, s) for s in shapes]
    pts = np.vstack([C.shape_corners(s) for s in shapes])
    lo, hi = pts.min(0) - 2 * step, pts.max(0) + 2 * step
    gr = [np.arange(lo[i], hi[i], step) for i in range(3)]
    X, Y, Z = np.meshgrid(*gr, indexing='ij')
    vol = C.ops_inside(ops, X.ravel(), Y.ravel(), Z.ravel()).reshape(X.shape).astype(float)
    vv, ff, _, _ = marching_cubes(vol, 0.5)
    vv = vv * step + lo
    return vv[ff][:, [0, 2, 1]]          # flip winding so normals point outwards


sv, horns = A.servos(L)
for holder, shapes in sv:
    nm = 'Servo on ' + holder; fn = nm.replace(' ', '_') + '.stl'
    write_stl(os.path.join(DST, fn), shapes_mesh(shapes)); rows.append([nm, fn, 40, 40, 45, holder])
for child, shapes in horns:
    nm = 'Horn on ' + child; fn = nm.replace(' ', '_') + '.stl'
    write_stl(os.path.join(DST, fn), shapes_mesh(shapes)); rows.append([nm, fn, 235, 235, 240, child])
print('servo and horn reference shapes: %d' % (len(sv) + len(horns)))

with open(os.path.join(DST, 'parts.csv'), 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['name', 'file', 'r', 'g', 'b', 'frame']); w.writerows(rows)
with open(os.path.join(DST, 'layout.csv'), 'w', newline='') as f:
    w = csv.writer(f); w.writerow(['key', 'value'])
    for k in ['D1', 'L2', 'L3', 'L4']:
        w.writerow([k, L[k]])
    for k, v in [('pinion_R', g['R']), ('grip_h0', g['h0']), ('grip_min', A.P['GRIP_MIN']),
                 ('grip_max', A.P['GRIP_MAX']), ('cube', A.P['CUBE']),
                 ('finger_x0', g['rk1']), ('finger_tip', g['tip'])]:
        w.writerow([k, v])
print('\nwrote', DST, '-', 'ALL PARTS MATCH THE DESIGN' if ok else 'SOME PARTS DO NOT MATCH')
