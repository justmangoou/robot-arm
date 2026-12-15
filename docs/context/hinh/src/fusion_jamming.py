# Granular-jamming gripper v4 (whole 10" latex balloon + dry coffee grounds), ONE printed part (PETG).
# Shape asked by the owner (16/12): hollow truncated cone like the suction head, D45 at the bottom,
# 30 mm tall from just under the tube channel to the cone bottom, then a straight D45 band (zip tie 2).
# The balloon covers everything below the tube; zip tie 1 on the neck (or the balloon neck is pulled out
# along the tube and zipped round it). Tube 3x5 sits LOOSE in a D5.8 channel (like the old 4x6 in D7),
# sealed with glue in the D7 counterbore and/or by the balloon.
#
#   z = 0 : snap mating face. Solid neck D26 z -8.5..2 with the horizontal tube channel at z -5.
#   Tube stops on a shoulder near the axis; a D3 hole drops into a short filter basket under the roof.
#   cone: outer D26 at z -8.5 -> D45 at z -38.5, wall 2.4; band D45 z -38.5..-48.5 with a round bead.
# Reuses helpers of fusion_magicball.py (snap copy, cyl, cylx, _new_comp, _add, _y_up). Units: mm.
import math
import adsk.core, adsk.fusion

exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_magicball.py', encoding='utf-8').read(), globals())

COMP_JAM = 'Jamming v4 - non cut'
OLD_COMPS = ('Jamming - than + chuong', 'Jamming v2 - than 1 chi tiet')

TOP_Z = 2.0
NECK_D = 26.0
TUBE_Z = -5.0                 # horizontal tube axis
TUBE_HOLE = 5.8               # loose bore for tube OD 5 (owner: 5.7-5.9)
TUBE_STOP_X = 2.0             # tube end face (shoulder) this far from the axis
CBORE = (7.0, 3.0)            # glue counterbore at the entry: D, depth
CONE_TOP = TUBE_Z - TUBE_HOLE / 2 - 0.6        # just under the tube channel wall
CONE_H, CONE_D, WALL = 30.0, 45.0, 2.4
BAND_H = 10.0                                  # straight band for zip tie 2
BEAD_R = 1.2                                   # round bead at the band bottom (zip cannot slide off)
ROOF_T = 1.8                                   # roof under the tube channel
BASKET = (12.0, 6.0, 1.5)                      # D, height under the roof, wall
BASKET_HOLES = (8, 2.0)                        # radial holes: count, D
FILTER_GROOVE = (10.5, 1.0)                    # thread groove on the basket: root D, width


def torus(r, z, rminor):
    t = tb.createTorus(P(0, 0, 0), V(0, 0, 1), r / 10, rminor / 10)   # API ignores the centre z: move it
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(0, 0, z / 10)
    tb.transform(t, m)
    return t


def cone(z0, z1, r0, r1):
    return tb.createCylinderOrCone(P(0, 0, z0), r0 / 10, P(0, 0, z1), r1 / 10)


def zs():
    z_ct = CONE_TOP
    return z_ct, z_ct - CONE_H, z_ct - CONE_H - BAND_H, z_ct - ROOF_T


def make_hub():
    z_ct, z_cb, z_bb, z_roof = zs()
    R0, R1 = NECK_D / 2, CONE_D / 2
    body = cyl(0, 0, z_ct, TOP_Z, NECK_D)
    bool_(body, cone(z_cb, z_ct + 0.01, R1, R0), UNION)
    bool_(body, cyl(0, 0, z_bb, z_cb + 0.01, CONE_D), UNION)
    bool_(body, torus(R1, z_bb + BEAD_R, BEAD_R), UNION)
    bool_(body, cyl(0, 0, z_bb - 3, z_bb, CONE_D + 6), DIFF)
    # hollow: inner cone parallel to the outer one, roof under the tube channel
    slope = (R1 - R0) / CONE_H
    w = WALL * math.sqrt(1 + slope ** 2)
    ri_roof = R0 + slope * (z_ct - z_roof) - w
    bool_(body, cone(z_cb - 0.01, z_roof, R1 - w, ri_roof), DIFF)
    bool_(body, cyl(0, 0, z_bb - 1, z_cb, 2 * (R1 - WALL)), DIFF)
    # short filter basket under the roof, thread groove at the top, one row of holes, 4 floor holes
    bd, bh, bw = BASKET
    bool_(body, cyl(0, 0, z_roof - bh, z_roof + 0.01, bd), UNION)
    bool_(body, cyl(0, 0, z_roof - bh + 1.0, z_roof + 0.01, bd - 2 * bw), DIFF)
    g = cyl(0, 0, z_roof - 1.0 - FILTER_GROOVE[1], z_roof - 1.0, bd + 2)
    bool_(g, cyl(0, 0, z_roof - 3, z_roof, FILTER_GROOVE[0]), DIFF)
    bool_(body, g, DIFF)
    zh = z_roof - bh + 2.2
    n, hd = BASKET_HOLES
    for k in range(n):
        a = math.radians(k * 360.0 / n)
        bool_(body, tb.createCylinderOrCone(P(0, 0, zh), hd / 20, P(bd * math.cos(a), bd * math.sin(a), zh), hd / 20), DIFF)
    for k in range(4):
        a = math.radians(k * 90 + 45)
        bool_(body, cyl(2.5 * math.cos(a), 2.5 * math.sin(a), z_roof - bh - 1, z_roof - bh + 1.01, 1.5), DIFF)
    # snap, then the air path: loose tube bore -> shoulder -> D3.2 to the axis -> D3 down into the basket
    bool_(body, get_snap(), UNION)
    bool_(body, cylx(TUBE_STOP_X, R0 + 1, 0, TUBE_Z, TUBE_HOLE), DIFF)
    bool_(body, cylx(-1.6, TUBE_STOP_X + 0.01, 0, TUBE_Z, 3.2), DIFF)
    bool_(body, cyl(0, 0, z_roof - bh + 1.0, TUBE_Z, 3.0), DIFF)
    bool_(body, cylx(R0 - CBORE[1], R0 + 1, 0, TUBE_Z, CBORE[0]), DIFF)
    return body


def tube_model():
    """Silicone tube 3x5 (visual only): from 15 mm outside to the shoulder."""
    return cylx(TUBE_STOP_X, NECK_D / 2 + 15, 0, TUBE_Z, 5.0)


def _remove_old(root):
    for i in range(root.occurrences.count - 1, -1, -1):
        if root.occurrences.item(i).component.name in OLD_COMPS:
            root.occurrences.item(i).deleteMe()


def build_jamming(dx=-110.0, dz=-40.0):
    d = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    _remove_old(d.rootComponent)
    occ = _new_comp(d.rootComponent, COMP_JAM)
    dy = -zs()[2] + 1.0
    _add(occ.component, d, [('Than jamming v4 (in PETG)', _y_up(make_hub(), dx, dy, dz)),
                            ('Ong silicone 3x5 (mo phong, khong in)', _y_up(tube_model(), dx, dy, dz))])
    print('built jamming v4')


def check_jamming():
    hub, tube = make_hub(), tube_model()
    def solid(x, y, z):
        return hub.pointContainment(P(x, y, z)) == adsk.fusion.PointContainment.PointInsidePointContainment
    z_ct, z_cb, z_bb, z_roof = zs()
    print('hub %.1f cm3 = %.0f g PETG (100%%), lumps %d' % (hub.volume, hub.volume * 1.27, hub.lumps.count))
    t = tb.copy(tube)
    bool_(t, tb.copy(hub), adsk.fusion.BooleanTypes.IntersectionBooleanType)
    print('tube x hub overlap %.2f mm3 (expect 0: loose fit)' % (t.volume * 1000))
    print('cone top z %.1f, cone bottom z %.1f, band bottom z %.1f; cone height %.1f' % (z_ct, z_cb, z_bb, z_ct - z_cb))
    print('cone bottom outer: r22.4 solid %s, r22.6 empty %s' % (solid(0, 22.4, z_cb + 0.3), not solid(0, 22.6, z_cb + 0.3)))
    print('band r21.5 solid %s | inside r19 empty %s | bead r23.5 solid %s' % (solid(0, 21.5, z_cb - 5), not solid(0, 19, z_cb - 5), solid(0, 23.5, z_bb + BEAD_R)))
    rmid = 13 + 9.5 * (z_ct + 20) / CONE_H
    print('cone at z-20: outer r%.1f; r%.1f solid %s; r%.1f empty %s' % (rmid, rmid - 1.2, solid(0, rmid - 1.2, -20), rmid - 3.5, not solid(0, rmid - 3.5, -20)))
    print('roof r8 solid %s | tube bore x8 empty %s | shoulder x1 z%.1f solid %s | entry cbore x12 r3.2 empty %s' % (solid(0, 8, z_roof + 0.9), not solid(8, 0, TUBE_Z), TUBE_Z - 2.2, solid(1.0, 0, TUBE_Z - 2.2), not solid(12, 3.2, TUBE_Z)))
    print('drop hole empty %s | basket inside empty %s | basket hole r5.5 empty %s | groove r5.5 empty %s' % (not solid(0, 0, z_roof - 0.5), not solid(2.5, 0, z_roof - 3), not solid(5.5, 0, z_roof - BASKET[1] + 2.2), not solid(0, 5.6, z_roof - 1.5)))
    print('snap face to band bottom %.1f mm' % (-z_bb))
