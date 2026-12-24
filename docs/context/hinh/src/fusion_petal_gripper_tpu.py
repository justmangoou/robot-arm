# Petal gripper v2 for TPU 90A (23/12): same one-piece idea as fusion_petal_gripper.py (PETG, hinges snapped on first use:
# 1.0 mm strips printed upright, so bending peeled the layers apart). Changes: hinge 2.8 x 11, petals 2 mm thicker outside,
# two deep band grooves whose lip-side wall is a hook, so the rubber band cannot roll off towards the lip. No support, lip on the bed.
exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_petal_gripper.py', encoding='utf-8').read(), globals())

PRO = 35.0
HT, HW, HX = 2.8, 11.0, 32.4
PIV = (HX - HT / 2, (HZT + PZT) / 2)
BANDS = (4.0, 14.0)             # groove floors start this far above the lip
B_W, B_D, B_HOOK, B_NOSE = 4.0, 3.0, 1.2, 0.6      # flat width, depth, hook height, flat on the hook tip
COMP_T = 'Gripper canh hoa v2 - TPU'
_petals_v1 = make_petals


def band_cut(h):
    z0, r0 = PZL + h, PRO - B_D
    out = cone(z0, z0 + B_HOOK, r0 + 0.5, PRO - B_NOSE)
    bool_(out, cyl(0, 0, z0 + B_HOOK, z0 + B_W + B_D, 2 * PRO + 4), UNION)
    inn = cyl(0, 0, z0 - 1, z0 + B_W, 2 * r0)
    bool_(inn, cone(z0 + B_W, z0 + B_W + B_D + 1, r0, PRO + 1), UNION)
    return bool_(out, inn, DIFF)


def make_petals():
    global BAND
    BAND = (PZL + 6.5, 2.0, 0.8)                      # old groove, swallowed by the first new one
    b = _petals_v1()
    for h in BANDS:
        bool_(b, band_cut(h), DIFF)
    return b


def build_tpu(dx, dz=-40.0):
    d = star_doc()
    dy = EGG_H - EGG_DEPTH - PZL + 1
    comp = _new_comp(d.rootComponent, COMP_T).component
    up = lambda b: _y_up(b, dx, dy, dz)
    _add(comp, d, [('Gripper canh hoa v2 (in TPU, mieng xuong ban)', up(make_petal_body())),
                   ('Ong silicone 3x5 (mo phong, khong in)', up(make_p_tube())),
                   ('Trung D49 (vat mau, khong in)', up(p_egg()))])
    return comp


def check_tpu():
    b = make_petal_body()
    for z in (PZL + 6, PZL + 12, PZL + 16):
        print('petal wall at z', z, s_cross(b, (0, 0, z), (1, 0, 0), 15, 40))
    k = 30 * HW * HT ** 3 / 12 / (HZT - PZT)
    print('hinge Nmm/rad (E 30 MPa) %.0f, lip force for 3 mm closing %.2f N/petal' % (k, k * 3 / 29 / 29))
    check_petal()
