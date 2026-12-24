# Petal gripper v3 (24/12): v2 for TPU with the hinges redrawn as plain curved walls and rounded by real Fusion fillets.
exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_petal_gripper_tpu.py', encoding='utf-8').read(), globals())
exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_fillet_lib.py', encoding='utf-8').read(), globals())
COMP_T = 'Gripper canh hoa v3 - TPU'
HI = HX - HT                    # hinge inner radius
Z1 = HZT - 1.0                  # window sides start to lean here (45 deg)
_gp_v1 = grip_profile


def grip_profile():             # a little more flat top beside the hinge foot
    return _gp_v1()[:-3] + [(PZT - 4, 26.8), (PZT, 27.1), (PZT + 1, 27.9)]


def cage(n, w, z1, z_low, z_full, a0):
    """n arms of half width w that spread at 45 deg above z1; everything above z_full is kept."""
    c = cyl(0, 0, z_full, 30, 200)
    sec = lambda h: [(3, -h), (60, -h), (60, h), (3, h)]
    for k in range(n):
        up = z_full + 1 - z1
        bool_(c, turn(poly_solid([(z_full + 1, sec(w + up)), (z1, sec(w)), (z_low, sec(w))]), a0 + k * 360 / n), UNION)
    return c


def make_petal3():
    zg0, zg1, dg = H_GROOVE
    b = cyl(0, 0, zg0 + 2, TOP_Z, H_D)
    bool_(b, cone(zg0, zg0 + 2, dg / 2, H_D / 2), UNION)
    bool_(b, cyl(0, 0, zg1, zg0, dg), UNION)
    bool_(b, cone(H_FLANGE, zg1, H_D / 2, dg / 2), UNION)
    bool_(b, cyl(0, 0, S_TOP, H_FLANGE, H_D), UNION)
    bool_(b, cone(HZT, S_TOP, HX, H_D / 2), UNION)
    bool_(b, cyl(0, 0, PZT - 2, HZT, 2 * HX), UNION)
    zr = HZT + HI - 4
    bool_(b, cyl(0, 0, PZT - 3, HZT, 2 * HI), DIFF)
    bool_(b, cone(HZT, zr, HI, 4), DIFF)
    bool_(b, cone(zr, zr + 2.8, 4, 0.05), DIFF)                 # 35 deg tip instead of a flat D8 roof
    for seg in star_tube_path(H_BORE):
        if seg.boundingBox.minPoint.z * 10 < H_STOP + 0.5:
            seg = cyl(H_TUBE_X, 0, P_STOP, H_TUBE_Z - H_BEND_R, H_BORE)
        bool_(b, seg, DIFF)
    bool_(b, cylx(H_D / 2 - H_CBORE[1], H_D / 2 + 1, 0, H_TUBE_Z, H_CBORE[0]), DIFF)
    bool_(b, cyl(H_TUBE_X, 0, S_TOP - 1, P_STOP + 0.01, H_EXIT_D), DIFF)
    bool_(b, cage(PN, HW / 2, Z1, -60, -30, 0), INTER)
    bool_(b, star_snap(), UNION)
    return bool_(b, make_petals(), UNION)


def off(p, n):
    """Distance from the centre plane of the nearest of n arms, and angle from it (deg)."""
    a = math.degrees(math.atan2(p[1], p[0])) % (360 / n)
    a = min(a, 360 / n - a)
    return math.hypot(p[0], p[1]) * math.sin(math.radians(a)), a


R_ = lambda p: math.hypot(p[0], p[1])
near = lambda a, b, t=0.06: abs(a - b) < t


def build_p3(dx=-700.0, dz=-40.0):
    d = star_doc()
    dy = EGG_H - EGG_DEPTH - PZL + 1
    comp = _new_comp(d.rootComponent, COMP_T).component
    pt = Part(comp, d, 'Gripper canh hoa v3 (in TPU, mieng xuong ban)', make_petal3(), dx, dy, dz)
    w = HW / 2
    pt.fillet('Bo hong cua so', lambda q: all(near(p[2], Z1) and near(off(p, PN)[0], w) for p in q), 3)
    pt.fillet('Bo dinh cua so', lambda q: all(near(off(p, PN)[1], 22.5, .2) and -39 < p[2] < -30 for p in q), 1.5)
    pt.fillet('Bo gap ngoai', lambda q: all(near(p[2], HZT) and near(R_(p), HX) for p in q), 6)
    pt.fillet('Bo gap trong', lambda q: all(near(p[2], HZT) and near(R_(p), HI) for p in q), 4)
    pt.fillet('Bo canh nep', lambda q: near(off(q[2], PN)[0], w) and -49.5 < q[2][2] < -42 and near(q[2][0]**2 + q[2][1]**2, q[1][0]**2 + q[1][1]**2, 1), 1)
    pt.fillet('Bo chan nep', lambda q: all(near(p[2], PZT) and 29 < R_(p) < 33 and off(p, PN)[0] < w + .1 for p in q), 2)
    print('fails', pt.fails)
    return pt


def refs_p3(pt):
    up = lambda b: _y_up(b, *pt.off)
    _add(pt.comp, pt.d, [('Ong silicone 3x5 (mo phong, khong in)', up(make_p_tube())), ('Trung D49 (vat mau, khong in)', up(p_egg()))])


def names(pt, l):
    for b, n in zip(pt.comp.bRepBodies, l):
        b.name = n


def review_p3(pt):
    b = pt.model_copy()
    print('solid', b.isSolid, 'lumps', b.lumps.count, 'cm3 %.1f' % b.volume, bbox_mm(b), 'egg %.3f tube %.3f' % (s_ov(b, p_egg()), s_ov(b, make_p_tube())))
    print('hinge wall', s_cross(b, (0, 0, -45), (1, 0, 0), 20, 45))
    print('air blocked', [z for z in range(-12, -45, -1) if s_in(b, H_TUBE_X, 0, z)])
    support_report(b, PZL)
