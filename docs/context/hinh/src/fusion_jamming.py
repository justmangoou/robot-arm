# Granular-jamming gripper v3 (cut 10" latex balloon + dry coffee grounds), ONE printed part (PETG).
# Reuses the helpers of fusion_magicball.py (same folder): Multiboard snap copied from FULL ASSEMBLE,
# silicone tube 3x5 pushed THROUGH the body (R10 bend, 8 mm squeeze-seal).
#
# v3 (review round 2): bead under an 8 mm groove, filter tie groove, core D16 / wall 2, boss clear of the groove.
# Print SNAP-DOWN (support only under the D60 plate). Fill: ~35 ml coffee in the cut cup (held in a glass),
# hub cavity filled level with the rim (~66 ml) while upside down, then invert the hub onto the cup and clamp.
# Jamming is a demo tool: bag D55 is wider than the tray pitch allows (neighbour face ~24 mm from the axis).
# Why v2 (review 15/12): a whole 10" balloon hung from a neck clamp leaves ~100 mm of empty latex above
# the coffee, and the old D70 bell mouth was wider than the balloon (relaxed D ~55) so it never backed the bag.
# Now the balloon is CUT (~90 mm from the tip) and its cut edge is clamped on a D55 groove of a skirt whose
# outside matches the balloon. The coffee fills the skirt + a soft cap below the rim.
#
#   z = 0 : snap mating face. Top plate + rounded lip D60 (z -9..2), outside the membrane.
#   z -17..-9 : clamp groove, root D55 (2 rubber bands + wide zip tie), bead D58.5 below it.
#   skirt OD55 / ID51 down to a full-round rim at z -35.
#   core D16 hangs from the plate: solid around the tube seal, then a filter basket (wrap coffee filter paper).
# Units: mm.
import math
import adsk.core, adsk.fusion

exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_magicball.py', encoding='utf-8').read(), globals())

COMP_JAM = 'Jamming v2 - than 1 chi tiet'
OLD_COMPS = ('Jamming - than + chuong',)

TOP_Z = 2.0
LIP = (-9.0, 2.0, 60.0, 1.5)        # z range, outer D, edge round radius
GROOVE = (-17.0, -9.0, 55.0)        # z range (8 mm: 2 bands + zip tie), root D (= balloon relaxed D0 = 2*W/pi)
BEAD = (-19.0, -17.0, 58.5)         # lower flank of the groove so the clamp cannot slide; 45 deg chamfer below
SKIRT = (-35.0, 55.0, 51.0)         # rim z, outer D (= groove root), inner D
CORE_D = 16.0
FILTER_GROOVE = (-22.25, -20.75, 14.0)  # thread groove to tie the filter-paper sock
ROOF_Z, LIP_ID = -1.0, 55.0         # roof z -1..2; lip ring r27.5..30 (saves ~15 g vs a solid plate)
BOSS_D = 10.0                       # around the side-entry channel
TUBE_Z = -3.5                       # side entry centre (counterbore -7..0, boss -8.5..1.5, groove top -9)
BEND_R = 10.0
SEAL_D, SEAL_L = 4.8, 8.0           # print a test coupon: bore must grip the 5 mm tube
SHOULDER = (-24.0, -23.0, 3.2)      # tube end stops on this step (seal -23..-15)
CHAMBER = (-31.0, -24.0, 12.0)      # filter basket inside
BASKET_BOTTOM = -32.0
HOLE_ROWS, HOLE_D = (-25.0, -27.5, -30.0), 2.0
NECK_D = LIP[2]                     # used by tube_path(): side entry starts at the lip surface


def torus(r, z, rminor):
    t = tb.createTorus(P(0, 0, 0), V(0, 0, 1), r / 10, rminor / 10)   # API ignores the centre z: move it
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(0, 0, z / 10)
    tb.transform(t, m)
    return t


def make_hub():
    z0, z1, d, rr = LIP
    R = d / 2
    # rounded lip band: core + cylinder + two tori on the outer edges
    body = cyl(0, 0, z0, z1, d - 2 * rr)
    bool_(body, cyl(0, 0, z0 + rr, z1 - rr, d), UNION)
    bool_(body, torus(R - rr, z0 + rr, rr), UNION)
    bool_(body, torus(R - rr, z1 - rr, rr), UNION)
    bool_(body, cyl(0, 0, z0 - 0.01, ROOF_Z, LIP_ID), DIFF)                 # hollow lip: roof + ring only
    # groove ring + skirt with a full-round rim
    rim_z, so, si = SKIRT
    bool_(body, cyl(0, 0, GROOVE[0], z0 + 0.01, GROOVE[2]), UNION)
    bool_(body, cyl(0, 0, rim_z, GROOVE[0] + 0.01, so), UNION)
    bool_(body, cyl(0, 0, BEAD[0], BEAD[1] + 0.01, BEAD[2]), UNION)
    rb = (BEAD[2] - so) / 2
    bool_(body, tb.createCylinderOrCone(P(0, 0, BEAD[0] - rb), so / 20, P(0, 0, BEAD[0] + 0.01), BEAD[2] / 20), UNION)
    bool_(body, cyl(0, 0, rim_z - 2, z0, si), DIFF)                       # hollow skirt
    bool_(body, torus((so + si) / 4, rim_z, (so - si) / 4), UNION)          # rim round
    bool_(body, cyl(0, 0, rim_z - 5, rim_z, so + 2), DIFF)                  # keep exact rim height
    bool_(body, torus((so + si) / 4, rim_z, (so - si) / 4), UNION)
    # core: solid around the seal, then the filter basket
    bool_(body, cyl(0, 0, BASKET_BOTTOM, ROOF_Z + 0.01, CORE_D), UNION)
    bool_(body, cylx(0, R - 0.5, 0, TUBE_Z, BOSS_D), UNION)                 # solid boss around the side entry
    bool_(body, get_snap(), UNION)          # snap first, the channel is cut through its embedded part
    for seg in tube_path(BEND_D):
        bool_(body, seg, DIFF)
    bool_(body, cyl(0, 0, SHOULDER[1] - 0.01, SHOULDER[1] + SEAL_L, SEAL_D), DIFF)
    bool_(body, cyl(0, 0, SHOULDER[0] - 0.01, SHOULDER[1] + 0.01, SHOULDER[2]), DIFF)
    bool_(body, cyl(0, 0, CHAMBER[0], CHAMBER[1], CHAMBER[2]), DIFF)
    bool_(body, cylx(NECK_D / 2 - 2.0, NECK_D / 2 + 1, 0, TUBE_Z, 7.0), DIFF)   # sealant counterbore
    ft = cyl(0, 0, FILTER_GROOVE[0], FILTER_GROOVE[1], CORE_D + 2)
    bool_(ft, cyl(0, 0, FILTER_GROOVE[0] - 1, FILTER_GROOVE[1] + 1, FILTER_GROOVE[2]), DIFF)
    bool_(body, ft, DIFF)
    for i, zz in enumerate(HOLE_ROWS):
        for k in range(8):
            a = math.radians(k * 45 + (22.5 if i == 1 else 0))
            bool_(body, tb.createCylinderOrCone(P(0, 0, zz), HOLE_D / 20,
                                                P(10 * math.cos(a), 10 * math.sin(a), zz), HOLE_D / 20), DIFF)
    for k in range(4):
        a = math.radians(k * 90 + 45)
        bool_(body, cyl(3.5 * math.cos(a), 3.5 * math.sin(a), BASKET_BOTTOM - 1, CHAMBER[0] + 0.5, HOLE_D), DIFF)
    return body


def _remove_old(root):
    for i in range(root.occurrences.count - 1, -1, -1):
        if root.occurrences.item(i).component.name in OLD_COMPS:
            root.occurrences.item(i).deleteMe()


def build_jamming(dx=-110.0, dz=-40.0):
    d = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    _remove_old(d.rootComponent)
    occ = _new_comp(d.rootComponent, COMP_JAM)
    dy = -SKIRT[0] + 2.0
    _add(occ.component, d, [('Than jamming v2 (in PETG, infill 100%)', _y_up(make_hub(), dx, dy, dz)),
                            ('Ong silicone 3x5 (mo phong, khong in)', _y_up(tube_model(), dx, dy, dz))])
    print('built jamming v2')


def check_jamming():
    hub = make_hub()
    tube = tube_model()
    vol = lambda b: b.volume * 1000
    print('hub volume %.0f mm3, lumps %d' % (vol(hub), hub.lumps.count))
    t = tb.copy(tube)
    bool_(t, tb.copy(hub), adsk.fusion.BooleanTypes.IntersectionBooleanType)
    print('tube x hub overlap %.1f mm3 (expect squeeze seal only)' % vol(t))

    def solid(x, y, z):
        return hub.pointContainment(P(x, y, z)) == adsk.fusion.PointContainment.PointInsidePointContainment
    print('groove root r27.5 z-12 solid:', solid(27.3, 0, -12), '| r27.7 empty:', not solid(27.7, 0, -12))
    print('skirt wall r26.7 z-25 solid:', solid(0, 26.7, -25), '| inside r24 z-25 empty:', not solid(0, 24, -25))
    print('rim z-35.5 r26.75 solid:', solid(0, 26.75, -35.5), '| z-36.3 empty:', not solid(0, 26.75, -36.3), '| roof z0 r20 solid:', solid(0, 20, 0), '| under roof z-4 r20 empty:', not solid(0, 20, -4))
    print('lip r29.8 z-3 solid:', solid(0, 29.8, -3), '| plate top z1.5 r20 solid:', solid(0, 20, 1.5))
    print('basket hollow z-26 r3:', not solid(3, 0, -26), '| basket holes open r8.5 z-24:', not solid(8.5, 0, -25))
    print('seal wall r2.5 z-18 solid:', solid(2.5, 0, -19), '| chamber roof tube end z-23')
    # coffee volume = skirt inside below the plate minus the core, plus a cap ~20 mm below the rim
    v_cav = (math.pi * (SKIRT[2] / 2) ** 2 * (LIP[0] - SKIRT[0]) + math.pi * (LIP_ID / 2) ** 2 * (ROOF_Z - LIP[0])
             - math.pi * (CORE_D / 2) ** 2 * (ROOF_Z - BASKET_BOTTOM))
    print('cavity under the roof to the rim %.0f ml (fill: ~35 ml in the cut cup + hub cavity full)' % (v_cav / 1000))
