"""
4 DOF desk arm - printable parts, part by part (matches the MATLAB model in ..\\..\\arm_params.m).

Run inside Autodesk Fusion:  Utilities > Scripts and Add-Ins > Scripts > ArmParts > Run
Creates:
  "4DOF Arm - PARTS"      every printable part as its own component, lying the way it prints
  "4DOF Arm - ASSEMBLED"  the same parts put together in a pick pose (view only)
and exports one STL per part to EXPORT_DIR.

Servos: base, shoulder, elbow = MG996R;  wrist + gripper = SG90.
Kinematics (same as MATLAB):  shoulder axis 80 mm above the table, upper arm 105, forearm 100,
wrist axis -> gripper centre 70 mm. Everything in millimetres.
Measure your servos with calipers; if they differ, change the PARAMETERS and run again.

Coordinates: X forward, Y left, Z up. All joint axes 2-4 are parallel to Y. Every link is built in its
own frame (joint axis = local Y axis through the origin, link pointing along +X); world Y values are
kept, so the "Y stack" below decides what sits next to what.
"""

import math
import os
import traceback

EXPORT_DIR = r'G:\PROJECTS\pi\arm4dof\fusion\exports'

# ============================================================================
# PARAMETERS (mm)
# ============================================================================
P = dict(
    FIT=0.30,                 # clearance per side around servo bodies
    PILOT_M3=2.5,             # pilot hole for the MG996R tab screws (M3 self-tapping)
    PILOT_M2=1.6,             # pilot hole for the SG90 tab screws (the small screws in the bag)
    # ---- MG996R ----
    MG_L=40.7, MG_W=19.7, MG_H=37.0,          # case
    MG_TAB_Z=26.0, MG_TAB_T=2.5, MG_TAB_L=54.5, MG_HOLE_DX=49.5, MG_HOLE_DY=10.0,
    MG_SHAFT_X=10.0,                           # shaft centre from the case end
    MG_HORN_TOP=45.0,                          # top face of the round horn, from the case bottom
    MG_HORN_D=24.0, MG_HORN_T=2.5,             # round disc horn
    # ---- SG90 ----
    SG_L=22.8, SG_W=12.4, SG_H=22.7,
    SG_TAB_Z=15.7, SG_TAB_T=2.5, SG_TAB_L=32.3, SG_HOLE_DX=27.8,
    SG_SHAFT_X=6.0,
    SG_HORN_TOP=30.5,                          # top face of the single-arm horn
    SG_HORN_T=2.0, SG_HUB_D=7.6, SG_ARM_W=5.6, SG_ARM_L=17.0,
    # ---- arm (same as MATLAB arm_params.m) ----
    D1=80.0, L2=105.0, L3=100.0, L4=70.0,
    # ---- printed parts ----
    BASE_D=110.0, BASE_WALL=3.0, BASE_FLOOR=3.0, FLANGE_D=130.0,
    TT_D=104.0, TT_T=7.5, GAP=0.5,
    T_UA=5.0, T_FA=6.0, T_HAND=3.5, HAND_Y0=18.5,
    CUBE=25.0,
    # ---- parallel gripper: SG90 turns a pinion, two racks slide opposite ways, one finger each ----
    GEAR_M=1.5, GEAR_Z=12, GEAR_FACE=6.0,      # module, teeth, gear width (pitch radius = 9 mm)
    GRIP_X=44.0,                               # pinion back face, measured from the wrist axis
    FINGER_T=5.0,                              # finger plate thickness
    GRIP_MIN=5.0, GRIP_MAX=20.0,               # half opening range (10..40 mm between the fingers)
)


# ============================================================================
# Shape primitives (plain Python, mm). A part = ordered list of (+1 add / -1 cut, shape)
# ============================================================================
def box(x0, x1, y0, y1, z0, z1):
    return ('box', (min(x0, x1), max(x0, x1), min(y0, y1), max(y0, y1), min(z0, z1), max(z0, z1)))


def cyl(p1, p2, r):
    return ('cyl', (tuple(p1), tuple(p2), r))


def obox(centre, u, v, lu, lv, lw):
    """Box with any orientation: sides lu along u, lv along v, lw along u x v (unit vectors)."""
    return ('obox', (tuple(centre), tuple(u), tuple(v), lu, lv, lw))


def xcyl(y, z, x0, x1, r):
    return cyl((x0, y, z), (x1, y, z), r)


def ycyl(x, z, y0, y1, r):
    return cyl((x, y0, z), (x, y1, z), r)


def zcyl(x, y, z0, z1, r):
    return cyl((x, y, z0), (x, y, z1), r)


# ---- 4x4 matrices (rows), mm ----
def mat_mul(A, B):
    return [[sum(A[i][k] * B[k][j] for k in range(4)) for j in range(4)] for i in range(4)]


def T(x, y, z):
    return [[1, 0, 0, x], [0, 1, 0, y], [0, 0, 1, z], [0, 0, 0, 1]]


def Rz(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [[c, -s, 0, 0], [s, c, 0, 0], [0, 0, 1, 0], [0, 0, 0, 1]]


def Ry(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [[c, 0, s, 0], [0, 1, 0, 0], [-s, 0, c, 0], [0, 0, 0, 1]]


def Rx(deg):
    c, s = math.cos(math.radians(deg)), math.sin(math.radians(deg))
    return [[1, 0, 0, 0], [0, c, -s, 0], [0, s, c, 0], [0, 0, 0, 1]]


def chain(*Ms):
    out = T(0, 0, 0)
    for M in Ms:
        out = mat_mul(out, M)
    return out


# ============================================================================
# Layout: where every servo sits (the Y stack is solved from the gripper outwards)
# ============================================================================
def layout(p=P):
    L = dict(p)
    mg_tab_top = p['MG_TAB_Z'] + p['MG_TAB_T']
    sg_tab_top = p['SG_TAB_Z'] + p['SG_TAB_T']
    L['hand_y0'] = p['HAND_Y0']                           # hand plate (on the wrist horn)
    L['hand_y1'] = L['hand_y0'] + p['T_HAND']
    # wrist SG90, horn facing +Y into the hand plate
    L['wrist_horn'] = L['hand_y0'] + p['SG_HORN_T']
    L['wrist_bot'] = L['wrist_horn'] - p['SG_HORN_TOP']
    L['fa_y0'] = L['wrist_bot'] + sg_tab_top              # forearm plate: wrist tabs on its -Y face
    L['fa_y1'] = L['fa_y0'] + p['T_FA']
    # elbow MG996R, horn facing -Y into the forearm plate
    L['elbow_horn'] = L['fa_y1'] - p['MG_HORN_T']
    L['elbow_bot'] = L['elbow_horn'] + p['MG_HORN_TOP']
    L['ua_y1'] = L['elbow_bot'] - mg_tab_top              # upper arm plate: elbow tabs on its +Y face
    L['ua_y0'] = L['ua_y1'] - p['T_UA']
    # shoulder MG996R, horn facing +Y into the upper arm plate
    L['sh_horn'] = L['ua_y0'] + p['MG_HORN_T']
    L['sh_bot'] = L['sh_horn'] - p['MG_HORN_TOP']
    L['hold_y0'] = L['sh_bot'] + mg_tab_top               # shoulder holder plate: tabs on its -Y face
    L['hold_y1'] = L['hold_y0'] + 4.0
    # base MG996R standing up, horn under the turntable
    L['base_bot'] = p['BASE_FLOOR']
    L['base_horn'] = L['base_bot'] + p['MG_HORN_TOP']
    L['tt_z0'] = L['base_horn'] - p['MG_HORN_T']           # horn pocket opens on the underside
    L['tt_z1'] = L['tt_z0'] + p['TT_T']
    L['wall_top'] = L['tt_z0'] - p['GAP']
    return L


def servo_pieces(kind, origin, eL, eH, p=P):
    """Servo dummy (offline checker only): list of shapes in the holder frame.
    origin = shaft axis at the case bottom plane, eL = direction the case extends from the shaft,
    eH = direction of the shaft (towards the horn). Axis-aligned only."""
    k = 'MG' if kind == 'MG996R' else 'SG'
    Lc, W, H = p[k + '_L'], p[k + '_W'], p[k + '_H']
    sx, tz, tt, tl = p[k + '_SHAFT_X'], p[k + '_TAB_Z'], p[k + '_TAB_T'], p[k + '_TAB_L']
    eW = (eH[1] * eL[2] - eH[2] * eL[1], eH[2] * eL[0] - eH[0] * eL[2], eH[0] * eL[1] - eH[1] * eL[0])

    def wbox(l0, l1, w0, w1, h0, h1):
        pts = []
        for l in (l0, l1):
            for w in (w0, w1):
                for h in (h0, h1):
                    pts.append([origin[i] + l * eL[i] + w * eW[i] + h * eH[i] for i in range(3)])
        lo = [min(q[i] for q in pts) for i in range(3)]
        hi = [max(q[i] for q in pts) for i in range(3)]
        return box(lo[0], hi[0], lo[1], hi[1], lo[2], hi[2])

    ext = (tl - Lc) / 2
    out = [wbox(-sx, Lc - sx, -W / 2, W / 2, 0, H),
           wbox(-sx - ext, Lc - sx + ext, -W / 2, W / 2, tz, tz + tt)]
    top = p[k + '_HORN_TOP'] - (p['MG_HORN_T'] if k == 'MG' else 4.0)
    boss_r = 6.0 if k == 'MG' else 5.5
    boss_top = H + (3.0 if k == 'MG' else 4.0)
    a = [origin[i] + H * eH[i] for i in range(3)]
    b = [origin[i] + min(boss_top, top) * eH[i] for i in range(3)]
    out.append(cyl(a, b, boss_r))
    c = [origin[i] + top * eH[i] for i in range(3)]
    if top - min(boss_top, top) > 0.1:
        out.append(cyl(b, c, 2.5))                              # spline
    return out


# ============================================================================
# Parts (each in its own frame)
# ============================================================================
def part_base(L):
    f, top = L['BASE_FLOOR'], L['wall_top']
    R, Ri = L['BASE_D'] / 2, L['BASE_D'] / 2 - L['BASE_WALL']
    sx, Lc, W = L['MG_SHAFT_X'], L['MG_L'], L['MG_W']
    ext = (L['MG_TAB_L'] - Lc) / 2
    tabz = L['base_bot'] + L['MG_TAB_Z']
    xc = (Lc - 2 * sx) / 2
    ops = [(+1, zcyl(0, 0, 0, f, L['FLANGE_D'] / 2)),
           (+1, zcyl(0, 0, 0, top, R)),
           (-1, zcyl(0, 0, f, top + 1, Ri)),
           (+1, box(-sx - ext - 1, Lc - sx + ext + 1, -W / 2 - 3.2, W / 2 + 3.2, f, tabz)),     # servo cradle
           (-1, box(-sx - L['FIT'], Lc - sx + L['FIT'], -W / 2 - L['FIT'], W / 2 + L['FIT'], f, tabz + 1)),
           (-1, box(Lc - sx - 1, Lc - sx + ext + 2, -5, 5, f, f + 9)),                         # servo wire notch
           (-1, box(Ri - 3, R + 1, -7, 7, f, f + 10))]                                          # cable exit
    for dx in (-L['MG_HOLE_DX'] / 2, L['MG_HOLE_DX'] / 2):
        for dy in (-L['MG_HOLE_DY'] / 2, L['MG_HOLE_DY'] / 2):
            ops.append((-1, zcyl(xc + dx, dy, tabz - 12, tabz + 1, L['PILOT_M3'] / 2)))
    for k in range(4):
        a = math.radians(45 + 90 * k)
        ops.append((-1, zcyl(60 * math.cos(a), 60 * math.sin(a), -1, f + 1, 2.2)))
    return ops


def horn_disc_cuts(axis, centre, face, depth_dir, L):
    """Round MG996R horn: pocket + screwdriver hole + 4 small screw holes."""
    r = L['MG_HORN_D'] / 2 + 0.3
    hd = L['MG_HORN_T']
    ops = []
    if axis == 'z':
        x, y = centre
        z0, z1 = (face - 0.1, face + hd) if depth_dir > 0 else (face - hd, face + 0.1)
        ops.append((-1, zcyl(x, y, z0, z1, r)))
        ops.append((-1, zcyl(x, y, face - 30, face + 30, 3.5)))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            ops.append((-1, zcyl(x + 8.5 * math.cos(a), y + 8.5 * math.sin(a), face - 30, face + 30, 0.9)))
    else:
        x, z = centre
        y0, y1 = (face - 0.1, face + hd) if depth_dir > 0 else (face - hd, face + 0.1)
        ops.append((-1, ycyl(x, z, y0, y1, r)))
        ops.append((-1, ycyl(x, z, face - 30, face + 30, 3.5)))
        for k in range(4):
            a = math.radians(45 + 90 * k)
            ops.append((-1, ycyl(x + 8.5 * math.cos(a), z + 8.5 * math.sin(a), face - 30, face + 30, 0.9)))
    return ops


def part_turntable(L):
    z0, z1 = L['tt_z0'], L['tt_z1']
    sx, Lc, W = L['MG_SHAFT_X'], L['MG_L'], L['MG_W']
    ax = L['D1']
    y0, y1 = L['hold_y0'], L['hold_y1']
    xb0, xb1 = -(Lc - sx), sx                     # shoulder servo case, extending backwards (-X)
    xc = (xb0 + xb1) / 2
    F = L['FIT']
    ops = [(+1, zcyl(0, 0, z0, z1, L['TT_D'] / 2)),
           (+1, box(xb0, xb1, L['sh_bot'], y0, z1, ax - W / 2 - F)),                  # cradle under the servo
           (+1, box(-41, 20, y0, y1, z1, ax + W / 2 + 6)),                            # tab plate
           (+1, box(-41, -37, -14, y0, z1, ax - W / 2 - F)),                          # back gusset (under the tabs)
           (+1, box(16, 20, -14, y0, z1, ax - W / 2 - F)),                            # front gusset
           (-1, box(xb0 - F, xb1 + F, y0 - 0.2, y1 + 0.2, ax - W / 2 - F, ax + W / 2 + F))]   # servo window
    ops += horn_disc_cuts('z', (0, 0), L['base_horn'], -1, L)      # base horn from below
    ops.append((-1, zcyl(0, 0, z0 - 1, ax - W / 2, 4.0)))          # screwdriver hole up through the cradle
    for dx in (-L['MG_HOLE_DX'] / 2, L['MG_HOLE_DX'] / 2):
        for dz in (-L['MG_HOLE_DY'] / 2, L['MG_HOLE_DY'] / 2):
            ops.append((-1, ycyl(xc + dx, ax + dz, y0 - 0.2, y1 + 0.2, L['PILOT_M3'] / 2)))
    return ops


def part_upper_arm(L):
    y0, y1 = L['ua_y0'], L['ua_y1']
    L2, sx, Lc, W, F = L['L2'], L['MG_SHAFT_X'], L['MG_L'], L['MG_W'], L['FIT']
    xb0, xb1 = L2 - (Lc - sx), L2 + sx            # elbow servo case, extending back towards the shoulder
    xc = (xb0 + xb1) / 2
    xh0, xh1 = xc - L['MG_HOLE_DX'] / 2, xc + L['MG_HOLE_DX'] / 2
    ops = [(+1, ycyl(0, 0, y0, y1, 17)),
           (+1, box(0, xb0 + 2, y0, y1, -11, 11)),
           (+1, box(xh0 - 4, xh1 + 4, y0, y1, -16, 16)),
           (-1, box(xb0 - F, xb1 + F, y0 - 1, y1 + 1, -W / 2 - F, W / 2 + F))]
    ops += horn_disc_cuts('y', (0, 0), y0, +1, L)                  # shoulder horn on the -Y face
    for x in (xh0, xh1):
        for dz in (-L['MG_HOLE_DY'] / 2, L['MG_HOLE_DY'] / 2):
            ops.append((-1, ycyl(x, dz, y0 - 1, y1 + 1, L['PILOT_M3'] / 2)))
    return ops


def part_forearm(L):
    y0, y1 = L['fa_y0'], L['fa_y1']
    L3, sx, Lc, W, F = L['L3'], L['SG_SHAFT_X'], L['SG_L'], L['SG_W'], L['FIT']
    xb0, xb1 = L3 - (Lc - sx), L3 + sx            # wrist servo case, extending back towards the elbow
    xc = (xb0 + xb1) / 2
    xh0, xh1 = xc - L['SG_HOLE_DX'] / 2, xc + L['SG_HOLE_DX'] / 2
    ops = [(+1, ycyl(0, 0, y0, y1, 17)),
           (+1, box(0, xb0 + 2, y0, y1, -10, 10)),
           (+1, box(xh0 - 4.5, xh1 + 3, y0, y1, -W / 2 - 3.3, W / 2 + 3.3)),
           (-1, box(xb0 - F, xb1 + F, y0 - 1, y1 + 1, -W / 2 - F, W / 2 + F))]
    ops += horn_disc_cuts('y', (0, 0), y1, -1, L)                  # elbow horn on the +Y face
    for x in (xh0, xh1):
        ops.append((-1, ycyl(x, 0, y0 - 1, y1 + 1, L['PILOT_M2'] / 2)))
    return ops


def sg_arm_horn_cuts(axis, c, face, depth_dir, arm_dir, L, extra_holes=True):
    """Single-arm SG90 horn pocket (hub + arm) + screwdriver hole + 2 tie holes."""
    d = L['SG_HORN_T']
    hr, aw, al = L['SG_HUB_D'] / 2, L['SG_ARM_W'] / 2, L['SG_ARM_L']
    ops = []
    if axis == 'y':
        x, z = c
        a0, a1 = (face - 0.1, face + d) if depth_dir > 0 else (face - d, face + 0.1)
        ops += [(-1, ycyl(x, z, a0, a1, hr)),
                (-1, box(x, x + al * arm_dir, a0, a1, z - aw, z + aw)),
                (-1, ycyl(x + al * arm_dir, z, a0, a1, 2.3)),
                (-1, ycyl(x, z, face - 20, face + 20, 2.75))]
        if extra_holes:
            for r in (10, 14):
                ops.append((-1, ycyl(x + r * arm_dir, z, face - 20, face + 20, 0.75)))
    else:
        x, y = c
        a0, a1 = (face - 0.1, face + d) if depth_dir > 0 else (face - d, face + 0.1)
        ops += [(-1, zcyl(x, y, a0, a1, hr)),
                (-1, box(x, x + al * arm_dir, y - aw, y + aw, a0, a1)),
                (-1, zcyl(x + al * arm_dir, y, a0, a1, 2.3)),
                (-1, zcyl(x, y, face - 20, face + 20, 2.75))]
        if extra_holes:
            for r in (10, 14):
                ops.append((-1, zcyl(x + r * arm_dir, y, face - 20, face + 20, 0.75)))
    return ops


def grip_layout(L):
    """Parallel gripper geometry in the hand frame (X along the hand, Y = closing direction, Z up
    when the arm is level). Pinion axis = the X axis through the gripper centre (y = 0, z = 0)."""
    g = {}
    m, z = L['GEAR_M'], L['GEAR_Z']
    g['R'] = m * z / 2                                   # pitch radius
    g['r_tip'], g['r_root'] = g['R'] + m, g['R'] - 1.25 * m
    g['pitch'] = math.pi * m
    g['x0'] = L['GRIP_X']; g['x1'] = g['x0'] + L['GEAR_FACE']          # pinion faces
    g['horn'] = g['x0'] + L['SG_HORN_T']                                # horn top (x)
    g['bot'] = g['horn'] - L['SG_HORN_TOP']                             # gripper servo case bottom (x)
    g['tab'] = g['bot'] + L['SG_TAB_Z'] + L['SG_TAB_T']                 # back block rear face
    g['blk1'] = g['x0'] - 1.3                                           # back block front face
    g['rk0'], g['rk1'] = g['x0'] - 1.0, g['x1'] + 1.0                   # rack bars (x)
    g['post0'], g['post1'] = g['rk1'] + 0.3, g['rk1'] + 3.0             # front guide post (x)
    g['bar0'] = g['R'] + 1.25 * m                                       # rack bar face (|z|)
    g['bar1'] = g['bar0'] + 5.0
    g['plate0'] = g['bar1'] + 0.3                                       # cover / floor inner face (|z|)
    g['plate1'] = g['plate0'] + 2.0
    g['h0'] = L['CUBE'] / 2                                             # half opening as modelled
    g['tip'] = L['L4'] + 6.0
    return g


def _pinion_teeth(g, x0, x1):
    out = []
    w = x1 - x0
    for k in range(int(round(2 * math.pi * g['R'] / g['pitch']))):
        a = math.radians(90 + k * 360.0 / round(2 * math.pi * g['R'] / g['pitch']))
        u = (0, math.cos(a), math.sin(a)); v = (0, -math.sin(a), math.cos(a))
        for r0, r1, tw in ((g['r_root'] - 0.6, g['R'] + 0.2, 2.1), (g['R'] + 0.2, g['r_tip'], 1.3)):
            c = ((x0 + x1) / 2, (r0 + r1) / 2 * u[1], (r0 + r1) / 2 * u[2])
            out.append((+1, obox(c, u, v, r1 - r0, tw, w)))
    return out


def part_pinion(L):
    g = grip_layout(L)
    ops = [(+1, xcyl(0, 0, g['x0'], g['x1'], g['r_root']))] + _pinion_teeth(g, g['x0'], g['x1'])
    # SG90 horn in the back face: hub + a short arm (cut the horn arm to ~6.5 mm from the centre)
    d = L['SG_HORN_T']
    ops += [(-1, xcyl(0, 0, g['x0'] - 0.1, g['x0'] + d, L['SG_HUB_D'] / 2)),
            (-1, box(g['x0'] - 0.1, g['x0'] + d, -L['SG_ARM_W'] / 2, L['SG_ARM_W'] / 2, 0, 6.0)),
            (-1, xcyl(0, 0, g['x0'] - 1, g['x1'] + 1, 2.75))]
    return ops


def part_rack(L, side):
    """side +1 = left rack (above the pinion, finger at +Y), -1 = right rack (below, finger at -Y)."""
    g = grip_layout(L)
    s = side
    h, ft = g['h0'], L['FINGER_T']
    z_bar = (s * g['bar0'], s * g['bar1'])
    y_in, y_out = s * h, s * (h + ft)
    ops = [(+1, box(g['rk0'], g['rk1'], s * (h - 26.0), y_out, *z_bar)),              # toothed bar
           (+1, box(g['rk1'], g['tip'], y_in, y_out, -s * 6.0, s * g['bar1']))]        # finger, forward of the gear
    # rack teeth (gaps centred on y = 0 at the modelled opening)
    for j in range(-3, 3):
        y = (j + 0.5) * g['pitch']
        for z0, z1, tw in ((g['R'] - 0.2, g['bar0'] + 0.1, 2.1), (g['R'] - L['GEAR_M'], g['R'] - 0.2, 1.3)):
            ops.append((+1, box(g['x0'], g['x1'], y - tw / 2, y + tw / 2, s * z0, s * z1)))
    return ops


def part_hand(L):
    g = grip_layout(L)
    hy0, hy1 = L['hand_y0'], L['hand_y1']
    sx, Lc, W, F = L['SG_SHAFT_X'], L['SG_L'], L['SG_W'], L['FIT']
    # gripper servo: shaft along +X on the gripper centre line, case extending towards -Y
    yb0, yb1 = -(Lc - sx), sx
    yc = (yb0 + yb1) / 2
    yh0, yh1 = yc - L['SG_HOLE_DX'] / 2, yc + L['SG_HOLE_DX'] / 2
    p0, p1 = g['plate0'], g['plate1']
    ymin = yh0 - 4.0
    ops = [(+1, ycyl(0, 0, hy0, hy1, 13)),                                         # wrist hub
           (+1, box(0, g['blk1'], hy0, hy1, -12, 12)),                              # hand plate
           (+1, box(g['tab'] - 4, g['blk1'], hy0, hy1, -p1, p0)),
           (+1, box(g['tab'], g['blk1'], ymin, hy1, -p1, p0)),                      # back block
           (+1, box(g['tab'], g['post1'], ymin, hy1, -p1, -p0)),                    # floor under the lower rack
           (+1, box(g['post0'], g['post1'], -3.5, 3.5, -p1, p0)),                   # front guide post
           (-1, box(g['tab'] - 0.2, g['bot'] + L['SG_H'] + 0.3, yb0 - F, yb1 + F, -W / 2 - F, W / 2 + F)),  # servo window
           (-1, xcyl(0, 0, g['tab'] - 0.2, g['blk1'] + 0.2, 6.0))]                  # gear-top boss + horn hub
    ops += sg_arm_horn_cuts('y', (0, 0), hy0, +1, +1, L)                           # wrist horn on the -Y face
    for y in (yh0, yh1):
        ops.append((-1, xcyl(y, 0, g['tab'] - 0.2, g['tab'] + 8, L['PILOT_M2'] / 2)))
    for x, y in cover_screws(L):
        ops.append((-1, zcyl(x, y, p0 - 8, p0 + 0.2, L['PILOT_M2'] / 2)))
    return ops


def cover_screws(L):
    g = grip_layout(L)
    return [((g['tab'] + g['blk1']) / 2, L['hand_y1'] - 4), ((g['tab'] + g['blk1']) / 2, -14.0),
            ((g['post0'] + g['post1']) / 2, 0.0)]


def part_cover(L):
    g = grip_layout(L)
    sx, Lc = L['SG_SHAFT_X'], L['SG_L']
    yc = (-(Lc - sx) + sx) / 2
    ymin = yc - L['SG_HOLE_DX'] / 2 - 4.0
    ops = [(+1, box(g['tab'], g['post1'], ymin, L['hand_y1'], g['plate0'], g['plate1']))]
    for x, y in cover_screws(L):
        ops.append((-1, zcyl(x, y, g['plate0'] - 1, g['plate1'] + 1, 1.2)))
    return ops


def part_cube(L):
    h = L['CUBE'] / 2
    return [(+1, box(-h, h, -h, h, -h, h))]


# ============================================================================
# Assembly
# ============================================================================
POSE = dict(q=(0.0, 70.0, -95.0, -65.0), grip=12.5)    # gripper pointing down, holding the 25 mm cube


def frames(L, q, grip=None):
    """grip = half opening between the fingers (mm). The two racks slide +/- and the pinion turns."""
    q1, q2, q3, q4 = q
    g = grip_layout(L)
    if grip is None:
        grip = g['h0']
    d = grip - g['h0']
    F = {}
    F['Base'] = T(0, 0, 0)
    F['Turntable'] = Rz(q1)
    F['Upper Arm'] = chain(Rz(q1), T(0, 0, L['D1']), Ry(-q2))
    F['Forearm'] = chain(F['Upper Arm'], T(L['L2'], 0, 0), Ry(-q3))
    F['Hand'] = chain(F['Forearm'], T(L['L3'], 0, 0), Ry(-q4))
    F['Gripper Cover'] = F['Hand']
    F['Pinion'] = chain(F['Hand'], Rx(-math.degrees(d / g['R'])))
    F['Rack Left'] = chain(F['Hand'], T(0, d, 0))
    F['Rack Right'] = chain(F['Hand'], T(0, -d, 0))
    F['Test Cube'] = chain(F['Hand'], T(L['L4'], 0, 0))
    return F


def all_parts(p=P):
    L = layout(p)
    parts = [  # name, colour, ops, print rotations
        ('Base', (60, 60, 68), part_base(L), []),
        ('Turntable', (236, 110, 158), part_turntable(L), []),
        ('Upper Arm', (236, 110, 158), part_upper_arm(L), [('x', -90)]),
        ('Forearm', (248, 160, 190), part_forearm(L), [('x', 90)]),
        ('Hand', (90, 90, 98), part_hand(L), []),
        ('Gripper Cover', (90, 90, 98), part_cover(L), []),
        ('Pinion', (250, 190, 40), part_pinion(L), [('y', 90)]),
        ('Rack Left', (200, 200, 205), part_rack(L, +1), [('y', -90)]),
        ('Rack Right', (200, 200, 205), part_rack(L, -1), [('y', -90)]),
        ('Test Cube', (50, 140, 240), part_cube(L), []),
    ]
    return L, parts


def servos(L):
    """Servo dummies for the offline checker: (holder part, shapes) and (child part, horn shapes)."""
    g = grip_layout(L)
    out = [('Base', servo_pieces('MG996R', (0, 0, L['base_bot']), (1, 0, 0), (0, 0, 1))),
           ('Turntable', servo_pieces('MG996R', (0, L['sh_bot'], L['D1']), (-1, 0, 0), (0, 1, 0))),
           ('Upper Arm', servo_pieces('MG996R', (L['L2'], L['elbow_bot'], 0), (-1, 0, 0), (0, -1, 0))),
           ('Forearm', servo_pieces('SG90', (L['L3'], L['wrist_bot'], 0), (-1, 0, 0), (0, 1, 0))),
           ('Hand', servo_pieces('SG90', (g['bot'], 0, 0), (0, -1, 0), (1, 0, 0)))]
    r = L['MG_HORN_D'] / 2
    horns = [('Turntable', [zcyl(0, 0, L['base_horn'] - L['MG_HORN_T'], L['base_horn'], r)]),
             ('Upper Arm', [ycyl(0, 0, L['sh_horn'] - L['MG_HORN_T'], L['sh_horn'], r)]),
             ('Forearm', [ycyl(0, 0, L['elbow_horn'], L['elbow_horn'] + L['MG_HORN_T'], r)]),
             ('Hand', [ycyl(0, 0, L['wrist_horn'] - 4, L['wrist_horn'], 3.5),
                       box(0, 16.5, L['wrist_horn'] - 1.5, L['wrist_horn'], -2.5, 2.5)]),
             ('Pinion', [xcyl(0, 0, g['horn'] - 4, g['horn'], 3.5),
                         box(g['horn'] - 1.5, g['horn'], -2.5, 2.5, 0, 5.8)])]     # horn arm cut to ~6 mm
    return out, horns


# ============================================================================
# Fusion builder
# ============================================================================
def _fusion_shape(tbm, shape):
    import adsk.core
    kind, a = shape
    cm = 0.1
    V = adsk.core.Vector3D.create
    Pt = adsk.core.Point3D.create
    if kind == 'box':
        x0, x1, y0, y1, z0, z1 = a
        ob = adsk.core.OrientedBoundingBox3D.create(
            Pt((x0 + x1) / 2 * cm, (y0 + y1) / 2 * cm, (z0 + z1) / 2 * cm),
            V(1, 0, 0), V(0, 1, 0), (x1 - x0) * cm, (y1 - y0) * cm, (z1 - z0) * cm)
        return tbm.createBox(ob)
    if kind == 'cyl':
        p1, p2, r = a
        return tbm.createCylinderOrCone(Pt(*[v * cm for v in p1]), r * cm, Pt(*[v * cm for v in p2]), r * cm)
    if kind == 'obox':
        c, u, v, lu, lv, lw = a
        ob = adsk.core.OrientedBoundingBox3D.create(Pt(*[q * cm for q in c]), V(*u), V(*v), lu * cm, lv * cm, lw * cm)
        return tbm.createBox(ob)
    raise ValueError(kind)


def _build_body(tbm, ops):
    import adsk.fusion
    U = adsk.fusion.BooleanTypes.UnionBooleanType
    Dff = adsk.fusion.BooleanTypes.DifferenceBooleanType
    body = None
    for sign, shape in ops:
        tool = _fusion_shape(tbm, shape)
        if body is None:
            body = tool
            continue
        tbm.booleanOperation(body, tool, U if sign > 0 else Dff)
    return body


def _appearance(app, design, name, rgb):
    import adsk.core
    try:
        existing = design.appearances.itemByName(name)
        if existing:
            return existing
        src = None
        for libname in ('Fusion Appearance Library', 'Fusion 360 Appearance Library'):
            lib = app.materialLibraries.itemByName(libname)
            if lib:
                for nm in ('Plastic - Glossy (White)', 'Plastic - Matte (White)', 'Paint - Enamel Glossy (White)'):
                    src = lib.appearances.itemByName(nm)
                    if src:
                        break
            if src:
                break
        if not src:
            return None
        ap = design.appearances.addByCopy(src, name)
        for prop in ap.appearanceProperties:
            cp = adsk.core.ColorProperty.cast(prop)
            if cp:
                cp.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 0)
        return ap
    except Exception:
        return None


def _new_design(app, title):
    import adsk.core, adsk.fusion
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    try:
        doc.name = title
    except Exception:
        pass
    design = adsk.fusion.Design.cast(app.activeProduct)
    try:
        design.designType = adsk.fusion.DesignTypes.DirectDesignType
    except Exception:
        pass
    return design


def _add_body(comp, tbody):
    import adsk.fusion
    design = adsk.fusion.Design.cast(comp.parentDesign)
    if design.designType == adsk.fusion.DesignTypes.DirectDesignType:
        return comp.bRepBodies.add(tbody)
    bf = comp.features.baseFeatures.add()
    bf.startEdit()
    try:
        b = comp.bRepBodies.add(tbody, bf)
    finally:
        bf.finishEdit()
    return b


def _new_comp(design, name):
    import adsk.core
    try:
        occ = design.rootComponent.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        occ.component.name = name
        return occ.component, occ
    except Exception:
        return design.rootComponent, None


def _fusion_matrix(M):
    import adsk.core
    m = adsk.core.Matrix3D.create()
    vals = []
    for i in range(4):
        for j in range(4):
            v = M[i][j]
            if j == 3 and i < 3:
                v *= 0.1           # mm -> cm
            vals.append(v)
    m.setWithArray(vals)
    return m


def _rot_matrix(rots):
    M = T(0, 0, 0)
    for axis, deg in rots:
        R = {'x': Rx, 'y': Ry, 'z': Rz}[axis](deg)
        M = mat_mul(R, M)
    return M


def _add_part(app, design, tbm, name, rgb, body, M):
    comp, occ = _new_comp(design, name)
    b = tbm.copy(body)
    tbm.transform(b, _fusion_matrix(M))
    fb = _add_body(comp, b)
    if fb is None or not fb.isValid:
        fb = comp.bRepBodies.item(comp.bRepBodies.count - 1)
    fb.name = name
    ap = _appearance(app, design, 'Arm ' + '-'.join(str(c) for c in rgb), rgb)
    if ap:
        fb.appearance = ap
    return occ, comp, fb


def run(context):
    import adsk.core, adsk.fusion
    app = adsk.core.Application.get()
    ui = app.userInterface
    problems = []
    try:
        tbm = adsk.fusion.TemporaryBRepManager.get()
        L, parts = all_parts()
        bodies = []
        for name, rgb, ops, rots in parts:
            try:
                bodies.append((name, rgb, _build_body(tbm, ops), rots))
            except Exception:
                problems.append('%s: build failed\n%s' % (name, traceback.format_exc(limit=1)))

        # ---------- PARTS: separate, lying in print orientation ----------
        design = _new_design(app, '4DOF Arm - PARTS')
        os.makedirs(EXPORT_DIR, exist_ok=True)
        em = design.exportManager
        cursor_x, row_y, exported = 0.0, 0.0, 0
        for name, rgb, body0, rots in bodies:
            R = _rot_matrix(rots)
            tmp = tbm.copy(body0)
            tbm.transform(tmp, _fusion_matrix(R))
            bb = tmp.boundingBox
            w = (bb.maxPoint.x - bb.minPoint.x) * 10
            d = (bb.maxPoint.y - bb.minPoint.y) * 10
            if cursor_x > 280:
                cursor_x, row_y = 0.0, row_y - 150.0
            M = mat_mul(T(cursor_x - bb.minPoint.x * 10, row_y - bb.minPoint.y * 10, -bb.minPoint.z * 10), R)
            occ, comp, fb = _add_part(app, design, tbm, name, rgb, body0, M)
            try:
                fn = os.path.join(EXPORT_DIR, name.replace(' ', '_') + '.stl')
                so = em.createSTLExportOptions(fb, fn)
                so.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
                em.execute(so)
                exported += 1
            except Exception:
                problems.append('%s: STL export failed (%s)' % (name, traceback.format_exc(limit=1)))
            cursor_x += w + 20.0
        try:
            em.execute(em.createSTEPExportOptions(os.path.join(EXPORT_DIR, '4DOF_Arm_all_parts.step')))
        except Exception:
            problems.append('STEP export failed')
        app.activeViewport.fit()

        # ---------- ASSEMBLED (view only) ----------
        try:
            design2 = _new_design(app, '4DOF Arm - ASSEMBLED')
            F = frames(L, POSE['q'], POSE['grip'])
            for name, rgb, body0, rots in bodies:
                _add_part(app, design2, tbm, name, rgb, body0, F[name])
            app.activeViewport.fit()
        except Exception:
            problems.append('ASSEMBLED view failed: %s' % traceback.format_exc(limit=1).strip().splitlines()[-1])

        msg = ('Done.\n\nCreated:\n  - "4DOF Arm - PARTS": %d separate parts, each lying the way it prints\n'
               '  - "4DOF Arm - ASSEMBLED": all parts together, parallel gripper holding the 25 mm cube\n\n'
               'STL files (%d): %s' % (len(bodies), exported, EXPORT_DIR))
        if problems:
            msg += '\n\nNotes:\n' + '\n'.join(problems)
        ui.messageBox(msg, '4DOF Arm')
    except Exception:
        ui.messageBox('Failed:\n{}'.format(traceback.format_exc()), '4DOF Arm')
