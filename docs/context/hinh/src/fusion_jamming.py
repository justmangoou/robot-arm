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
NECK_D = 36.0                 # solid neck under the snap: holds the tube bend + the fill hole
TUBE_Z = -5.0                 # horizontal tube axis at the side entry
TUBE_HOLE = 5.8               # loose bore for tube OD 5 (owner: 5.7-5.9)
BEND_R = 9.0                  # tube bend radius (horizontal -> vertical)
TUBE_X = 9.0                  # vertical run of the tube, off the axis (axis = coffee fill hole)
CBORE = (7.0, 3.0)            # glue counterbore at the entry: D, depth
FILL_D = 7.0                  # coffee fill hole down the axis, through the snap (TPU plug)
CONE_TOP = TUBE_Z - BEND_R - 1.0              # cone starts just under the end of the bend
CONE_H, CONE_D, WALL = 25.0, 45.0, 2.4
BAND_H = 10.0                                  # straight band for zip tie 2
BEAD_R = 1.2                                   # round bead at the band bottom (zip cannot slide off)
ROOF_T = 2.0                                   # roof thickness at the cone top
BASKET = (9.0, 6.0, 1.2)                       # filter basket under the tube: D, height, wall
BASKET_HOLES = (6, 1.8)                        # radial holes: count, D
FILTER_GROOVE = (7.6, 1.0)                     # thread groove on the basket: root D, width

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


def tube_path(dia):
    """Horizontal entry (+X) -> R bend -> vertical at x = TUBE_X down to the roof bottom."""
    cx, cz = TUBE_X + BEND_R, TUBE_Z - BEND_R
    z_roof = zs()[3]
    out = [cylx(cx, NECK_D / 2 + 1, 0, TUBE_Z, dia)]
    pts = [(cx - BEND_R * math.sin(math.pi / 2 * i / 14), cz + BEND_R * math.cos(math.pi / 2 * i / 14)) for i in range(15)]
    for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
        out.append(tb.createCylinderOrCone(P(x0, 0, z0), dia / 20, P(x1, 0, z1), dia / 20))
        out.append(tb.createSphere(P(x1, 0, z1), dia / 20))
    out.append(cyl(TUBE_X, 0, z_roof + 1.0, cz, dia))   # 1 mm of roof stays under the tube end = shoulder
    return out


def make_hub():
    z_ct, z_cb, z_bb, z_roof = zs()
    R0, R1 = NECK_D / 2, CONE_D / 2
    body = cyl(0, 0, z_ct, TOP_Z, NECK_D)
    bool_(body, cone(z_cb, z_ct + 0.01, R1, R0), UNION)
    bool_(body, cyl(0, 0, z_bb, z_cb, CONE_D), UNION)
    bool_(body, torus(R1, z_bb + BEAD_R, BEAD_R), UNION)
    bool_(body, cyl(0, 0, z_bb - 3, z_bb, CONE_D + 6), DIFF)
    # hollow: inner cone parallel to the outer one; the band uses the SAME inner radius (no step / slivers)
    slope = (R1 - R0) / CONE_H
    w = WALL * math.sqrt(1 + slope ** 2)
    ri_roof = R0 + slope * (z_ct - z_roof) - w
    bool_(body, cone(z_cb, z_roof, R1 - w, ri_roof), DIFF)
    bool_(body, cyl(0, 0, z_bb - 1, z_cb, 2 * (R1 - w)), DIFF)
    # filter basket under the tube (x = TUBE_X): thread groove at the top, radial holes, floor holes
    bd, bh, bw = BASKET
    bx = TUBE_X
    bool_(body, cyl(bx, 0, z_roof - bh, z_roof + 0.01, bd), UNION)
    bool_(body, cyl(bx, 0, z_roof - bh + 1.0, z_roof + 0.01, bd - 2 * bw), DIFF)
    gr = cyl(bx, 0, z_roof - 1.0 - FILTER_GROOVE[1], z_roof - 1.0, bd + 2)
    bool_(gr, cyl(bx, 0, z_roof - 3, z_roof, FILTER_GROOVE[0]), DIFF)
    bool_(body, gr, DIFF)
    zh = z_roof - bh + 2.4
    n, hd = BASKET_HOLES
    for k in range(n):
        a = math.radians(k * 360.0 / n + 30)
        bool_(body, tb.createCylinderOrCone(P(bx, 0, zh), hd / 20, P(bx + (bd / 2 + 0.6) * math.cos(a), (bd / 2 + 0.6) * math.sin(a), zh), hd / 20), DIFF)
    for k in range(3):
        a = math.radians(k * 120)
        bool_(body, cyl(bx + 1.8 * math.cos(a), 1.8 * math.sin(a), z_roof - bh - 1, z_roof - bh + 1.01, 1.3), DIFF)
    # snap, then the air path: loose bore with bend -> shoulder (D3.2) at the roof -> basket
    bool_(body, get_snap(), UNION)
    for seg in tube_path(TUBE_HOLE):
        bool_(body, seg, DIFF)
    bool_(body, cyl(TUBE_X, 0, z_roof - bh + 1.0, z_roof + 0.01, 3.2), DIFF)
    bool_(body, cylx(R0 - CBORE[1], R0 + 1, 0, TUBE_Z, CBORE[0]), DIFF)
    # coffee fill hole down the axis, through the snap and the roof
    bool_(body, cyl(0, 0, z_roof - 1, 12.0, FILL_D), DIFF)
    return body


def make_plug():
    """TPU push-in plug for the fill hole: tapered, flush with the snap face, D2 hole to pull it with a pin."""
    top = 7.95
    p = tb.createCylinderOrCone(P(0, 0, top - 10), (FILL_D - 0.4) / 20, P(0, 0, top), (FILL_D + 0.3) / 20)
    bool_(p, cyl(0, 0, top - 4, top + 1, 2.0), DIFF)
    return p


def tube_model():
    """Silicone tube 3x5 (visual only): entry stub, bend, vertical run to the shoulder."""
    b = None
    for seg in tube_path(5.0):
        if b is None:
            b = seg
        else:
            bool_(b, seg, UNION)
    bool_(b, cylx(NECK_D / 2, NECK_D / 2 + 15, 0, TUBE_Z, 5.0), UNION)
    return b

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
                            ('Nut bit lo do ca phe (in TPU)', _y_up(make_plug(), dx, dy, dz)),
                            ('Ong silicone 3x5 (mo phong, khong in)', _y_up(tube_model(), dx, dy, dz))])
    print('built jamming v4')


def check_jamming():
    hub, tube, plug = make_hub(), tube_model(), make_plug()
    def solid(b, x, y, z):
        return b.pointContainment(P(x, y, z)) == adsk.fusion.PointContainment.PointInsidePointContainment
    z_ct, z_cb, z_bb, z_roof = zs()
    print('hub %.1f cm3 = %.0f g PETG (100%%), lumps %d, faces %d' % (hub.volume, hub.volume * 1.27, hub.lumps.count, hub.faces.count))
    small = [f.area * 100 for f in hub.faces if f.area * 100 < 0.5]
    print('faces < 0.5 mm2 (slivers):', len(small), [round(a, 3) for a in small][:10])
    for name, other in (('tube', tube), ('plug', plug)):
        t = tb.copy(other)
        bool_(t, tb.copy(hub), adsk.fusion.BooleanTypes.IntersectionBooleanType)
        print('%s x hub overlap %.2f mm3' % (name, t.volume * 1000))
    print('cone top z %.1f, bottom z %.1f (height %.1f), band bottom z %.1f, total %.1f below snap face' % (z_ct, z_cb, z_ct - z_cb, z_bb, -z_bb))
    print('cone bottom r22.4 solid %s, r22.6 empty %s | band r21.5 solid %s, r19.5 empty %s | bead r23.5 solid %s' % (
        solid(hub, 0, 22.4, z_cb + 0.3), not solid(hub, 0, 22.6, z_cb + 0.3), solid(hub, 0, 21.5, z_cb - 5), not solid(hub, 0, 19.5, z_cb - 5), solid(hub, 0, 23.5, z_bb + BEAD_R)))
    print('fill hole: snap top z7 empty %s, z-5 empty %s, into cavity z%.1f empty %s | wall fill->tube x5.0 z-14 solid %s' % (
        not solid(hub, 0, 0, 7), not solid(hub, 0, 0, -5), z_roof - 0.5, not solid(hub, 0, 0, z_roof - 0.5), solid(hub, 5.0, 0, -14)))
    print('tube bore: horiz x16 empty %s | vertical x9 z-16 empty %s | shoulder x6.4 z%.1f solid %s | basket inside empty %s | basket hole empty %s' % (
        not solid(hub, 16, 0, TUBE_Z), not solid(hub, TUBE_X, 0, -16), z_roof + 0.5, solid(hub, TUBE_X - 2.6, 0, z_roof + 0.5),
        not solid(hub, TUBE_X, 0, z_roof - 3), not solid(hub, TUBE_X, 4.0, z_roof - BASKET[1] + 2.4)))
    print('neck wall outside the vertical tube: r%.1f' % (NECK_D / 2 - TUBE_X - TUBE_HOLE / 2))