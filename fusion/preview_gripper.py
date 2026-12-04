"""Close-up of the parallel gripper, closed on the cube and fully open -> preview/gripper.png"""
import os, importlib.util
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
spec = importlib.util.spec_from_file_location('PV', os.path.join(HERE, 'preview_arm.py'))
src = open(os.path.join(HERE, 'preview_arm.py'), encoding='utf-8').read()
src = src[:src.index('L, parts = A.all_parts()')]          # only the helper functions
ns = {'__file__': os.path.join(HERE, 'preview_arm.py')}
exec(src, ns)
A, mesh, xf, draw, equal = ns['A'], ns['mesh'], ns['xf'], ns['draw'], ns['equal']

L, parts = A.all_parts()
names = ['Hand', 'Pinion', 'Rack Left', 'Rack Right', 'Test Cube']
M = {n: (mesh(ops, 0.35), rgb) for n, rgb, ops, rot in parts if n in names}
sv, horns = A.servos(L)
servo = mesh([(+1, s) for s in dict(sv)['Hand']], 0.5)

fig = plt.figure(figsize=(16, 7.5))
for i, (h, title) in enumerate([(12.5, 'closed on the 25 mm cube'), (20.0, 'fully open (40 mm)')]):
    F = A.frames(L, (0, 0, 0, 0), h)
    ax = fig.add_subplot(1, 2, i + 1, projection='3d')
    allv = []
    for n, ((v, f), rgb) in M.items():
        if n == 'Test Cube' and h != 12.5:
            continue
        H = F['Hand']
        Fn = F[n]
        # show the gripper in the hand frame (undo the arm transform)
        Mloc = np.linalg.inv(np.array(H, float)) @ np.array(Fn, float)
        w = xf(v, Mloc); draw(ax, w, f, rgb, 0.95 if n != 'Test Cube' else 0.6); allv.append(w)
    v, f = servo; draw(ax, v, f, (40, 40, 45), 0.9)
    allv = np.vstack(allv); lo = np.array([10, -30, -25]); hi = np.array([85, 30, 25])
    equal(ax, lo, hi); ax.view_init(25, -125)
    ax.set_title('Parallel gripper - ' + title, fontsize=13)
    ax.set_xlabel('x (along the hand)'); ax.set_ylabel('y (fingers close)'); ax.set_zlabel('z')
fig.savefig(os.path.join(HERE, 'preview', 'gripper.png'), dpi=110, bbox_inches='tight')
print('saved preview/gripper.png')
