# Blow gripper v4 (24/12): v3 (rigid tube + balloon sleeve) with plain posts and arms rounded by real Fusion fillets.
exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_petal_gripper_v3.py', encoding='utf-8').read(), globals())
exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_blow_gripper_v3.py', encoding='utf-8').read(), globals())
COMP_B3 = 'Gripper thoi v4 - ong mang'
WP = PO_W / 2
Z2 = -37.0                      # window sides start to lean here


def make_blow4():
    b = cone(-35, -9, PO_O, 14)
    bool_(b, cyl(0, 0, Z_FOOT, -35, 2 * PO_O), UNION)
    bool_(b, cone(Z_FOOT - (PO_O - TO), Z_FOOT, TO, PO_O), UNION)
    bool_(b, cyl(0, 0, -9, TOP_Z, 28), UNION)
    bool_(b, cone(-36, -4, 36, 4), DIFF)
    bool_(b, cone(-4, -1.2, 4, 0.05), DIFF)                      # 35 deg tip instead of a flat D8 roof
    bool_(b, cyl(0, 0, Z_FOOT, -36, 2 * PO_I), DIFF)
    bool_(b, cyl(0, 0, -70, Z_FOOT + 1, 2 * TO - 4), DIFF)
    bool_(b, cage(4, WP, Z2, -70, -15, 45), INTER)
    bool_(b, star_snap(), UNION)
    t = cyl(0, 0, ZL + 1.2, ZR - 1.2, 2 * TO)
    bool_(t, cone(ZL, ZL + 1.2, TO - 1.2, TO), UNION)
    bool_(t, cone(ZR - 1.2, ZR, TO, TO - 1.2), UNION)
    bool_(t, groove(ZL + 3), DIFF)
    bool_(t, groove(ZR - 9), DIFF)
    h, xo = BOSS / 2, 38.5
    sec = lambda x1: [(TO - 2, -h), (x1, -h), (x1, h), (TO - 2, h)]
    zt = BZ - h - (xo - TO)
    bool_(t, poly_solid([(BZ + h, sec(xo)), (BZ - h, sec(xo)), (zt - 1, sec(TO - 1))]), UNION)
    bool_(t, cyl(0, 0, ZL - 1, ZR + 1, 2 * TI), DIFF)
    bool_(t, cone(ZL, ZL + 1.2, TI + 1.2, TI), DIFF)
    bool_(t, cone(ZR - 1.2, ZR, TI, TI + 1.2), DIFF)
    bool_(b, t, UNION)
    bool_(b, cylx(TO, xo + 1, 0, BZ, BORE), DIFF)
    bool_(b, cylx(TI - 1, TO + 0.1, 0, BZ, HOLE), DIFF)
    for k in range(8):
        bool_(b, turn(prism([(TI - 1, -.75), (TI + 1, -.75), (TI + 1, .75), (TI - 1, .75)], ZL + 9.5, ZR - 12), 45 * k), DIFF)
    r = cyl(0, 0, BZ - 1, BZ + 1, 2 * TI + 2)
    bool_(r, cone(BZ + 1, BZ + 2, TI + 1, TI), UNION)
    return bool_(b, r, DIFF)


def build_b4(dx=-500.0, dz=-40.0):
    d = star_doc()
    comp = _new_comp(d.rootComponent, COMP_B3).component
    pt = Part(comp, d, 'Gripper thoi v4 (in PETG, mieng xuong ban)', make_blow4(), dx, -ZL + 20, dz)
    A = lambda p: math.degrees(math.atan2(p[1], p[0])) % 90
    o4 = lambda p: R_(p) * abs(math.sin(math.radians(A(p) - 45)))      # distance from the post centre plane
    pt.fillet('Bo hong cua so', lambda q: all(near(p[2], Z2) and near(o4(p), WP) for p in q), 8)
    pt.fillet('Bo dinh cua so', lambda q: all(min(A(p), 90 - A(p)) < .3 and -29 < p[2] < -16 and R_(p) > 10 for p in q), 1.5)
    pt.fillet('Bo gap ngoai', lambda q: all(near(p[2], -35) and near(R_(p), PO_O) for p in q), 12)
    pt.fillet('Bo gap trong', lambda q: all(near(p[2], -36) and near(R_(p), PO_I) for p in q), 8)
    pt.fillet('Bo chan tru ngoai', lambda q: all(near(p[2], Z_FOOT) and near(R_(p), PO_O) for p in q), 6)
    pt.fillet('Bo day khe', lambda q: all(near(p[2], Z_FOOT) and near(R_(p), PO_I) for p in q), 2)
    pt.fillet('Bo canh tru', lambda q: near(o4(q[2]), WP) and -49 < q[2][2] < -38 and R_(q[2]) > 35, 1.2)
    for r in (2, 1.6, 1.2, 0.9):
        n = len(pt.fails)
        pt.fillet('Bo chan tru vao ong', lambda q: all(near(R_(p), TO, .1) and -60 < p[2] < -49.5 and o4(p) < WP + .3 for p in q), r)
        if len(pt.fails) == n:
            break
    pt.fillet('Bo canh ong hoi', lambda q: q[2][0] > TO + .5 and abs(q[2][1]) > 4.9 and abs(q[2][1]) < 5.1 and -72 < q[2][2] < -51, 1.5)
    pt.fillet('Bo chan ong hoi', lambda q: all(near(R_(p), TO, .1) and abs(p[1]) < 5.2 and p[0] > 0 and -71 < p[2] < -51 for p in q), 1.5)
    print('fails', pt.fails)
    return pt


def refs_b4(pt):
    up = lambda b: _y_up(b, *pt.off)
    _add(pt.comp, pt.d, [('Mang bong dang ong luc thoi (mo phong)', up(sleeve())), ('Ong silicone 3x5 (mo phong)', up(b_hose())),
                         ('Trung D49 (vat mau, khong in)', up(b_egg()))])


def review_b4(pt):
    b, e = pt.model_copy(), b_egg()
    print('solid', b.isSolid, 'lumps', b.lumps.count, 'cm3 %.1f' % b.volume, bbox_mm(b))
    print('overlap egg %.3f hose %.3f sleeve %.3f' % (s_ov(b, e), s_ov(b, b_hose()), s_ov(b, sleeve())), 'air blocked', [x for x in range(27, 41) if s_in(b, x, 0, BZ)])
    s = .5 ** .5
    print('post', [(z, s_cross(b, (0, 0, z), (s, s, 0), 20, 45)) for z in (-40, -45, -49, -51)])
    support_report(b, ZL)
