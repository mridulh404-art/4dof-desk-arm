"""Offline preview pictures of ArmParts.py (no Fusion needed): assembled view + every part.
Writes fusion/preview/assembled.png and fusion/preview/parts.png"""
import os, importlib.util
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection
from skimage.measure import marching_cubes

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('C', os.path.join(HERE, 'check_arm.py'))
C = importlib.util.module_from_spec(spec); spec.loader.exec_module(C)
A = C.A
OUT = os.path.join(HERE, 'preview'); os.makedirs(OUT, exist_ok=True)


def mesh(ops, step=0.6):
    pts = np.vstack([C.shape_corners(s) for sg, s in ops if sg > 0])
    lo, hi = pts.min(0) - 2 * step, pts.max(0) + 2 * step
    g = [np.arange(lo[i], hi[i], step) for i in range(3)]
    X, Y, Z = np.meshgrid(*g, indexing='ij')
    v = C.ops_inside(ops, X.ravel(), Y.ravel(), Z.ravel()).reshape(X.shape).astype(float)
    verts, faces, _, _ = marching_cubes(v, 0.5)
    return verts * step + lo, faces


def xf(verts, M):
    M = np.array(M, float)
    return verts @ M[:3, :3].T + M[:3, 3]


def draw(ax, verts, faces, rgb, alpha=1.0):
    pc = Poly3DCollection(verts[faces], facecolor=np.array(rgb) / 255, edgecolor='none', alpha=alpha)
    # simple shading by normal
    n = np.cross(verts[faces][:, 1] - verts[faces][:, 0], verts[faces][:, 2] - verts[faces][:, 0])
    n /= np.linalg.norm(n, axis=1, keepdims=True) + 1e-9
    shade = 0.55 + 0.45 * np.clip(n @ np.array([0.4, -0.5, 0.75]), 0, 1)
    pc.set_facecolor(np.clip(np.array(rgb)[None] / 255 * shade[:, None], 0, 1))
    pc.set_alpha(alpha)
    ax.add_collection3d(pc)


def equal(ax, lo, hi):
    c = (lo + hi) / 2; r = (hi - lo).max() / 2
    ax.set_xlim(c[0] - r, c[0] + r); ax.set_ylim(c[1] - r, c[1] + r); ax.set_zlim(c[2] - r, c[2] + r)


L, parts = A.all_parts()
meshes = {n: (mesh(ops), rgb, rot) for n, rgb, ops, rot in parts}

# ---------- assembled ----------
F = A.frames(L, A.POSE['q'], A.POSE['grip'])
sv, horns = A.servos(L)
fig = plt.figure(figsize=(11, 9)); ax = fig.add_subplot(projection='3d')
allv = []
for n, ((v, f), rgb, rot) in meshes.items():
    w = xf(v, F[n]); draw(ax, w, f, rgb); allv.append(w)
for holder, shapes in sv:
    v, f = mesh([(+1, s) for s in shapes], 0.8)
    draw(ax, xf(v, F[holder]), f, (40, 40, 45), 0.9)
lo = np.vstack(allv).min(0); hi = np.vstack(allv).max(0)
equal(ax, lo, hi); ax.view_init(22, -60); ax.set_title('4 DOF arm - assembled (dark = servos, for reference only)')
ax.set_xlabel('x'); ax.set_ylabel('y'); ax.set_zlabel('z')
fig.savefig(os.path.join(OUT, 'assembled.png'), dpi=110, bbox_inches='tight'); plt.close(fig)

# ---------- every part in print orientation ----------
fig = plt.figure(figsize=(17, 9))
for i, (n, ((v, f), rgb, rot)) in enumerate(meshes.items()):
    ax = fig.add_subplot(2, 5, i + 1, projection='3d')
    R = A._rot_matrix(rot)
    w = xf(v, R)
    draw(ax, w, f, rgb)
    equal(ax, w.min(0), w.max(0)); ax.view_init(30, -55)
    ext = w.max(0) - w.min(0)
    ax.set_title('%s\n%.0f x %.0f x %.0f mm' % (n, *ext), fontsize=10)
    ax.set_xticks([]); ax.set_yticks([]); ax.set_zticks([])
fig.suptitle('Printable parts (lying the way they print)', fontsize=14)
fig.savefig(os.path.join(OUT, 'parts.png'), dpi=100, bbox_inches='tight'); plt.close(fig)
print('saved', OUT)
