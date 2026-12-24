# One-piece PETG petal gripper (23/12, owner's idea): 8 petals on thin hinges, snap included, no clips, no screws.
# An 18" balloon goes over it: neck zip-tied in the hub groove, crown pushed into the mouth = membrane.
# One rubber band in the groove near the lip holds the balloon and pre-closes the petals.
# Frame: snap mating face z = 0, +Z to the robot, tube exits +X, lip at z = -74. Units: mm. Print: lip on the bed.
import math
exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_star_gripper.py', encoding='utf-8').read(), globals())

PN = 8
PRI, PRO = 27.0, 33.0           # petal inner / outer radius
PZL, PZT = -74.0, -50.0         # lip, petal top
PSLOT = 4.0                     # gap between petals
PC = 0.8                        # chamfer on the slot edges
HT, HW, HX = 1.0, 8.0, 31.0     # hinge thickness (2 lines of 0.5), width, distance of its outer face
HZT = -40.0                     # hinge top = shoulder bottom
PIV = (HX - HT / 2, (HZT + PZT) / 2)
BAND = (-66.0, 5.0, 1.5)        # rubber band groove: centre z, width, depth
P_STOP = -14.2
# Inner grip face: tooth tips follow the egg (equator at the lip, petals closed), valleys G_D deeper; V grooves cut the ribs into studs.
G_D, G_PITCH, G_TIP, G_UP = 1.1, 3.2, 0.7, 1.3      # depth, pitch, flat tip, height of the flank that overhangs in print
G_H0, G_ROWS = 1.2, 5
G_ANG = (-9.0, 0.0, 9.0)
G_CLOSE = 2.4
EGG_DEPTH = 34.0                # egg tip above the lip
COMP_P = 'Gripper canh hoa - 1 khoi'


def ring(zr_out, zr_in):
    """Revolved solid from lists of (z, r), top to bottom, minus the inner one."""
    def rev(l):
        b = None
        for (z0, r0), (z1, r1) in zip(l, l[1:]):
            c = cone(z1, z0, r1, r0)
            b = c if b is None else bool_(b, c, UNION)
        return b
    return bool_(rev(zr_out), rev(zr_in), DIFF)


def grip_r(h):
    return EGG_R * math.sqrt(1 - (h / (EGG_H / 2)) ** 2) + G_CLOSE * (1 - h / (PIV[1] - PZL))


def grip_profile():
    """(z, r) of the inner face, bottom to top."""
    p = [(-1.0, grip_r(G_H0) + 2.2), (G_H0, grip_r(G_H0))]
    for i in range(G_ROWS):
        h = G_H0 + i * G_PITCH
        a, b, c = h + G_TIP, h + G_PITCH - G_UP, h + G_PITCH
        p += [(a, grip_r(a)), (b, grip_r(b) + G_D), (c, grip_r(c))]
    h = c + G_TIP
    p += [(h, grip_r(h)), (h + 4.0, 27.2), (PZT - PZL, 27.6), (PZT - PZL + 1, 29.0)]
    return [(PZL + h, r) for h, r in p]


def make_petals():
    zb, w, dp = BAND
    out = [(PZT, PRO - 0.5), (PZT - 0.5, PRO), (zb + w / 2, PRO), (zb + w / 2 - dp, PRO - dp), (zb - w / 2 + dp, PRO - dp),
           (zb - w / 2, PRO), (PZL + 1.2, PRO), (PZL, PRO - 1.2)]
    inn = grip_profile()[::-1]
    b = ring(out, inn)
    hs = [0.0, 4.5, 9.0, 13.0, G_H0 + G_ROWS * G_PITCH + G_TIP + 1.0]
    for h0, h1 in zip(hs, hs[1:]):                               # vertical V grooves, following the curved face
        r0, r1 = grip_r(h0), grip_r(h1)
        n = math.hypot(h1 - h0, r1 - r0)
        for k in range(PN):
            for g in G_ANG:
                a = math.radians(k * 360 / PN + g)
                c, s = math.cos(a), math.sin(a)
                ur, uz = (r1 - r0) / n, (h1 - h0) / n
                nr, nz, q = uz, -ur, .5 ** .5
                rm = (r0 + r1) / 2
                bx = adsk.core.OrientedBoundingBox3D.create(P(rm * c, rm * s, PZL + (h0 + h1) / 2), V(ur * c, ur * s, uz),
                                                            V((nr * c - s) * q, (nr * s + c) * q, nz * q), (n + 0.6) / 10, G_D * 2 * q / 10, G_D * 2 * q / 10)
                bool_(b, tb.createBox(bx), DIFF)
    h, a, c = PSLOT / 2, PRI + PC, PRO - PC
    pts = [(18, -h), (c, -h), (c + 3, -h - 3), (c + 3, h + 3), (c, h), (18, h)]
    for k in range(PN):
        bool_(b, turn(prism(pts, PZL - 2, PZT + 2), (k + 0.5) * 360 / PN), DIFF)
    return b


def make_hinge():
    """Flat 1.0 strip on +X that flares into the petal and the shoulder (stacked sections of concave arcs)."""
    ri, ro, rw, rt = 2.0, 1.4, 2.5, 3.0          # radii: inner face, outer face at the petal, sides at the petal, sides at the shoulder

    def arc(d, r):                               # growth of a quarter fillet at distance d from the end face
        return 0.0 if d >= r else r if d <= 0 else r - math.sqrt(r * r - (r - d) ** 2)
    zs_ = {HZT + 1.6, HZT, PZT, PZT - 0.6}
    zs_ |= {PZT + rw * (i / 14) ** 2 for i in range(15)} | {HZT - 2.0 * (i / 14) ** 2 for i in range(15)}
    zc, dz = HZT - rt * math.tan(math.pi / 8), rt * math.sin(math.pi / 4)
    zs_ |= {zc + dz * i / 8 for i in range(9)}
    rings = []
    for z in sorted(zs_, reverse=True):
        b, u = z - PZT, HZT - z
        x0 = HX - HT - max(arc(b, ri), arc(u, 2.0))
        x1 = HX + max(arc(b, ro), 0.4 * max(0, 1 - max(u, 0) / 3.0) ** 2)
        s = min(max(z - zc, 0), dz)
        w = HW / 2 + arc(b, rw) + rt - math.sqrt(rt * rt - s * s)
        rings.append((z, [(x0, -w), (x1, -w), (x1, w), (x0, w)]))
    h = poly_solid(rings)
    env = cone(HZT, S_TOP, HX + 0.3, H_D / 2)    # never outside the shoulder / petal surfaces
    bool_(env, cyl(0, 0, HZT - 3, HZT, 2 * HX + 0.6), UNION)
    bool_(env, cyl(0, 0, PZT - 5, HZT - 3, 2 * PRO - 1), UNION)
    return bool_(h, env, INTER)


def make_petal_body():
    zg0, zg1, dg = H_GROOVE
    b = cyl(0, 0, zg0 + 2, TOP_Z, H_D)
    bool_(b, cone(zg0, zg0 + 2, dg / 2, H_D / 2), UNION)         # 45 deg: prints without support
    bool_(b, cyl(0, 0, zg1, zg0, dg), UNION)
    bool_(b, cone(H_FLANGE, zg1, H_D / 2, dg / 2), UNION)
    bool_(b, cyl(0, 0, S_TOP, H_FLANGE, H_D), UNION)
    bool_(b, cone(HZT, S_TOP, HX + 0.3, H_D / 2), UNION)
    bool_(b, star_snap(), UNION)
    ri = HX - HT - 0.45                                          # shoulder inside, 45 deg up to a D8 roof
    bool_(b, cone(HZT, HZT + ri - 4, ri, 4), DIFF)
    for seg in star_tube_path(H_BORE):
        if seg.boundingBox.minPoint.z * 10 < H_STOP + 0.5:        # replace the straight end
            seg = cyl(H_TUBE_X, 0, P_STOP, H_TUBE_Z - H_BEND_R, H_BORE)
        bool_(b, seg, DIFF)
    bool_(b, cylx(H_D / 2 - H_CBORE[1], H_D / 2 + 1, 0, H_TUBE_Z, H_CBORE[0]), DIFF)
    bool_(b, cyl(H_TUBE_X, 0, S_TOP - 1, P_STOP + 0.01, H_EXIT_D), DIFF)
    hd = PIV[0] * math.sin(math.pi / PN) - HW / 2 * math.cos(math.pi / PN)
    for k in range(PN):                                          # roof-shaped window tops, no bridges
        a = math.radians((k + 0.5) * 360 / PN)
        ob = adsk.core.OrientedBoundingBox3D.create(P(28 * math.cos(a), 28 * math.sin(a), HZT), V(math.cos(a), math.sin(a), 0),
                                                    V(-math.sin(a) * .5 ** .5, math.cos(a) * .5 ** .5, .5 ** .5), 2.0, hd * 2 ** .5 / 10, hd * 2 ** .5 / 10)
        bool_(b, tb.createBox(ob), DIFF)
    for k in range(PN):
        bool_(b, turn(make_hinge(), k * 360 / PN), UNION)
    return bool_(b, make_petals(), UNION)


def make_p_tube():
    b = None
    for seg in star_tube_path(5.0):
        if seg.boundingBox.minPoint.z * 10 < H_STOP + 0.5:
            seg = cyl(H_TUBE_X, 0, P_STOP, H_TUBE_Z - H_BEND_R, 5.0)
        b = seg if b is None else bool_(b, seg, UNION)
    return bool_(b, cylx(H_D / 2, H_D / 2 + 15, 0, H_TUBE_Z, 5.0), UNION)


def p_egg(depth=EGG_DEPTH):
    return make_egg(PZL + depth - EGG_TIP)


def one_petal(k, closing):
    """Petal k turned about its hinge so that the lip moves inward by `closing`."""
    b = make_petals()
    bool_(b, turn(prism([(0, 0), (60, -60 * math.tan(math.pi / PN)), (60, 60 * math.tan(math.pi / PN))], -80, -46), 0), INTER)
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.asin(closing / (PIV[1] - PZL)), V(0, 1, 0), P(PIV[0], 0, PIV[1]))
    tb.transform(b, m)
    return turn(b, k * 360 / PN)


def build_petal(dx=-600.0, dz=-40.0):
    d = star_doc()
    dy = EGG_H - EGG_DEPTH - PZL + 1
    comp = _new_comp(d.rootComponent, COMP_P).component
    up = lambda b: _y_up(b, dx, dy, dz)
    _add(comp, d, [('Gripper canh hoa (in PETG, mieng xuong ban)', up(make_petal_body())),
                   ('Ong silicone 3x5 (mo phong, khong in)', up(make_p_tube())),
                   ('Trung D49 (vat mau, khong in)', up(p_egg()))])
    return comp


def check_petal():
    b, egg, tube = make_petal_body(), p_egg(), make_p_tube()
    print('solid', b.isSolid, 'lumps', b.lumps.count, 'vol cm3 %.2f solid mass %.1f g' % (b.volume, b.volume * RHO_PETG), 'bbox', bbox_mm(b))
    print('overlap egg %.3f tube %.3f' % (s_ov(b, egg), s_ov(b, tube)))
    print('egg lowered', [(k, round(s_ov(b, p_egg(EGG_DEPTH - k)), 3)) for k in range(-2, 36, 6)])
    print('overhang <45 deg (zmin, zmax, angle, mm2):', overhangs(b, 1, PZL))
    q0 = one_petal(0, 1.0)
    p0 = one_petal(0, 0)
    print('closing 1 moves lip bbox', bbox_mm(p0), bbox_mm(q0))
    for dep in (18, 24, 30, 34):
        e = p_egg(dep)
        print('depth', dep, 'closing: egg overlap | petal-petal', [(c, round(s_ov(one_petal(0, c), e), 2), round(s_ov(one_petal(0, c), one_petal(1, c)), 2))
                                                                  for c in (2, 2.4, 2.8, 3.2, 4, 4.4, 4.8, 5.2, 5.6)])
    print('hinge wall', [s_cross(b, (0, 0, z), (1, 0, 0), 20, 40) for z in (-39.5, -40.5, -41, -42, -45, -48, -49, -49.8)], s_cross(b, (0, 0, -44), (1, 0, 0), 20, 40), 'shoulder at 0deg z-38', s_cross(b, (0, 0, -38), (1, 0, 0), 5, 40),
          'z-25', s_cross(b, (0, 0, -25), (-1, 0, 0), 5, 40), 'neck z-13', s_cross(b, (0, 0, -13), (-1, 0, 0), 0, 40), 'z-16', s_cross(b, (0, 0, -16), (-1, 0, 0), 0, 40))
    air = [(H_TUBE_X, z) for z in range(-12, -45, -1)]
    print('air path blocked at', [z for x, z in air if s_in(b, x, 0, z)])


def export_petal(path):
    d = star_doc()
    b = make_petal_body()
    m = adsk.core.Matrix3D.create()
    m.translation = V(0, 0, -PZL / 10)
    tb.transform(b, m)
    comp = _new_comp(d.rootComponent, 'tam - xuat stl')
    _add(comp.component, d, [('stl', b)])
    o = d.exportManager.createSTLExportOptions(comp.component.bRepBodies.item(0), path)
    o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
    o.isBinaryFormat = True
    ok = d.exportManager.execute(o)
    comp.deleteMe()
    print('export', ok)
