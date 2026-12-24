# Blow gripper v3 (23/12, owner's sketch): rigid open tube + balloon SLEEVE (balloon cut open at both ends) lining it.
# The sleeve is folded outwards over the upper and the lower rim and zip-tied in a groove at each. Air goes between tube and
# sleeve, the sleeve bulges inwards round the object. Nothing is fixed in the middle (v2: the magnet seat was blown off).
# One PETG part, snap included. Frame: snap mating face z = 0, +Z to the robot, hose on +X. Print: lower rim on the bed.
import math
exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_star_gripper.py', encoding='utf-8').read(), globals())

TI, TO = 28.0, 32.0             # tube inner / outer radius
ZR, ZL = -38.0, -78.0           # upper rim, lower rim
PO_I, PO_O, PO_W = 36.0, 40.0, 12.0       # four posts outside the upper groove
Z_FOOT = -50.0                  # bottom of the gap between post and tube
GR_D, GR_W = 2.0, 4.0           # zip groove depth, floor width
BZ = -57.0                      # hose port height
BORE, HOLE, BOSS = 5.8, 3.0, 10.0
ZC = (ZR + ZL) / 2
COMP_B3 = 'Gripper thoi v3 - ong mang'


def groove(z0):
    """Zip groove, floor z0 .. z0 + GR_W, 45 deg upper wall (printable), square lower wall."""
    t = cyl(0, 0, z0, z0 + GR_W + GR_D, 2 * TO + 2)
    i = cyl(0, 0, z0 - 1, z0 + GR_W, 2 * (TO - GR_D))
    bool_(i, cone(z0 + GR_W, z0 + GR_W + GR_D + 1.5, TO - GR_D, TO + 1.5), UNION)
    return bool_(t, i, DIFF)


def make_blow3():
    b = cone(-35, -9, PO_O, 14)
    bool_(b, cyl(0, 0, -36, -35, 2 * PO_O), UNION)
    bool_(b, cone(-36, -4, 36, 4), DIFF)
    bool_(b, cyl(0, 0, -9, TOP_Z, 28), UNION)
    bool_(b, cone(-9 + 0.0, -4, 9, 4), DIFF)                     # keep the 45 deg roof open inside the hub
    bool_(b, star_snap(), UNION)
    hd = 38 * math.sin(math.pi / 4) - PO_W / 2 * math.cos(math.pi / 4)
    q = .5 ** .5
    for k in range(4):                                           # pointed windows: fingers and zip tie get to the upper rim
        a = math.radians(k * 90)
        c, s = math.cos(a), math.sin(a)
        ob = adsk.core.OrientedBoundingBox3D.create(P(30 * c, 30 * s, -36), V(c, s, 0), V(-s * q, c * q, q), 4.4, hd * 2 ** .5 / 10, hd * 2 ** .5 / 10)
        bool_(b, tb.createBox(ob), DIFF)
    low = cyl(0, 0, Z_FOOT, -35.5, 2 * PO_O)
    bool_(low, cyl(0, 0, Z_FOOT, -30, 2 * PO_I), DIFF)
    bool_(low, cone(Z_FOOT - (PO_O - TO), Z_FOOT, TO, PO_O), UNION)
    bool_(low, cyl(0, 0, -70, -30, 2 * TO - 4), DIFF)
    x = None
    w = PO_W / 2
    for k in range(4):
        p = turn(prism([(20, -w), (45, -w), (45, w), (20, w)], -70, -30), 45 + 90 * k)
        x = p if x is None else bool_(x, p, UNION)
    bool_(b, bool_(low, x, INTER), UNION)
    t = cyl(0, 0, ZL + 1.2, ZR - 1.2, 2 * TO)
    bool_(t, cone(ZL, ZL + 1.2, TO - 1.2, TO), UNION)
    bool_(t, cone(ZR - 1.2, ZR, TO, TO - 1.2), UNION)
    h, xo = BOSS / 2, PO_O
    sec = lambda x1: [(TO - 2, -h), (x1, -h), (x1, h), (TO - 2, h)]
    bool_(t, poly_solid([(BZ + h, sec(xo)), (BZ - h, sec(xo)), (BZ - h - (xo - TO), sec(TO - 0.2))]), UNION)
    bool_(t, cyl(0, 0, ZL - 1, ZR + 1, 2 * TI), DIFF)
    bool_(t, cone(ZL, ZL + 1.2, TI + 1.2, TI), DIFF)             # soft edges for the latex
    bool_(t, cone(ZR - 1.2, ZR, TI, TI + 1.2), DIFF)
    bool_(t, groove(ZL + 3), DIFF)
    bool_(t, groove(ZR - 9), DIFF)
    bool_(b, t, UNION)
    bool_(b, cylx(TO, xo + 1, 0, BZ, BORE), DIFF)
    bool_(b, cylx(TI - 1, TO + 0.1, 0, BZ, HOLE), DIFF)
    for k in range(8):                                           # channels: air reaches the whole sleeve and gets out again
        bool_(b, turn(prism([(TI - 1, -.75), (TI + 1, -.75), (TI + 1, .75), (TI - 1, .75)], ZL + 9.5, ZR - 12), 45 * k), DIFF)
    r = cyl(0, 0, BZ - 1, BZ + 1, 2 * TI + 2)
    bool_(r, cone(BZ + 1, BZ + 2, TI + 1, TI), UNION)
    bool_(b, r, DIFF)
    return b


def sleeve(blown=True):
    """Inflated sleeve, touching the egg (picture only)."""
    out = [(ZR, 27.9), (ZR - 6, 26.4), (ZR - 11, 25.1), (ZL + 11, 25.1), (ZL + 6, 26.4), (ZL, 27.9)]
    def rev(l, d, e):
        b = None
        for (z0, r0), (z1, r1) in zip(l, l[1:]):
            c = cone(z1, z0, r1 - d, r0 - d) if r0 != r1 else cyl(0, 0, z1, z0, 2 * (r0 - d))
            b = c if b is None else bool_(b, c, UNION)
        return b
    return bool_(rev(out, 0, 0), rev(out, 0.4, 0), DIFF)


def b_egg(dz=0.0):
    return make_egg(ZC + dz + EGG_H / 2 - EGG_TIP)


def b_hose():
    return cylx(TO, TO + 28, 0, BZ, 5.0)


def check3():
    b, e = make_blow3(), b_egg()
    print('solid', b.isSolid, 'lumps', b.lumps.count, 'cm3 %.1f' % b.volume, bbox_mm(b), 'egg', bbox_mm(e))
    print('egg centred %.3f, hose %.3f, sleeve-body %.3f, sleeve-egg %.3f' % (s_ov(b, e), s_ov(b, b_hose()), s_ov(b, sleeve()), s_ov(sleeve(), e)))
    print('egg moving in from below', [(k, round(s_ov(b, b_egg(-k)), 3)) for k in range(-6, 60, 6)])
    print('air line blocked at x', [x for x in range(27, 41) if s_in(b, x, 0, BZ)])
    s = 0.7071
    print('along post dir: z-45', s_cross(b, (0, 0, -45), (s, s, 0), 20, 45), 'z-20', s_cross(b, (0, 0, -20), (s, s, 0), 0, 45), 'z-52', s_cross(b, (0, 0, -52), (s, s, 0), 20, 45))
    print('axis', s_cross(b, (0, 0, -40), (0, 0, 1), 0, 50))
    agg = {}
    for z0, z1, a, m, k in overhangs(b, 1, ZL):
        if a < 43:
            key = (round(z0, 1), round(z1, 1), a, k)
            agg[key] = round(agg.get(key, 0) + m, 1)
    print('overhangs <43', {k: v for k, v in agg.items() if v > 1})


def build3(dx, dz=-40.0):
    d = star_doc()
    dy = -ZL + 20
    comp = _new_comp(d.rootComponent, COMP_B3).component
    up = lambda b: _y_up(b, dx, dy, dz)
    _add(comp, d, [('Gripper thoi v3 (in PETG, mieng xuong ban)', up(make_blow3())),
                   ('Mang bong dang ong luc thoi (mo phong)', up(sleeve())),
                   ('Ong silicone 3x5 (mo phong)', up(b_hose())),
                   ('Trung D49 (vat mau, khong in)', up(b_egg()))])


def export3(path):
    d = star_doc()
    b = make_blow3()
    m = adsk.core.Matrix3D.create()
    m.translation = V(0, 0, -ZL / 10)
    tb.transform(b, m)
    comp = _new_comp(d.rootComponent, 'tam - xuat stl')
    _add(comp.component, d, [('stl', b)])
    o = d.exportManager.createSTLExportOptions(comp.component.bRepBodies.item(0), path)
    o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
    o.isBinaryFormat = True
    ok = d.exportManager.execute(o)
    comp.deleteMe()
    print('export', ok)
