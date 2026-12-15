# Granular-jamming gripper (balloon + dry coffee grounds), bell shaped, for the robot arm.
# Reuses the helpers of fusion_magicball.py (same folder): Multiboard snap copied from FULL ASSEMBLE,
# silicone tube 3x5 pushed THROUGH the body (R10 bend, 8 mm squeeze-seal), no printed part is a vacuum wall
# to the outside: the balloon neck is clamped on the hub neck, everything below the clamp is inside the balloon.
#
# Two printed parts (PETG):
#   HUB  = snap + flange D58 (3 x M3 clearance holes) + neck D26 with balloon groove + filter basket D18
#          (tube ends on the basket roof; 24 side holes + 4 bottom holes; wrap filter cloth around it).
#   BELL = top ring (3 heat-set inserts D4.4) + cone opening to a D70 mouth with a rounded bead.
#          A U-slot in the ring lets the tube (sticking out of the hub side) drop in from above.
# Assembly order (why the bell is a separate part): see the chat / report. Units: mm.
import math, os
import adsk.core, adsk.fusion

_src = os.path.join(os.path.dirname(__file__) if '__file__' in globals() else
                    'D:/Robot arm/robot-arm/docs/context/hinh/src', 'fusion_magicball.py')
exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_magicball.py', encoding='utf-8').read(), globals())

COMP_JAM = 'Jamming - than + chuong'

# ---- hub ----
NECK_D = 26.0
TOP_Z = 2.0                     # snap mating face at z=0, embedded 2 mm
FLANGE = (-1.0, 2.0, 58.0)      # z range, diameter
SCREW_R, SCREW_ANG = 24.0, (60, 180, 300)   # tube exits at 0 deg (+X)
TUBE_Z = -5.0                   # tube centre at the side entry, under the flange
BEND_R = 10.0
GROOVE = (-13.0, -10.0, 23.0)   # balloon clamp groove (zip tie + rubber band)
NECK_BOTTOM = -30.0
CHAMBER = (-40.0, -26.0, 12.0)  # basket inside: z range, diameter (tube end sits on its roof at -26)
SEAL_L = 8.0
BASKET = (-42.0, NECK_BOTTOM, 18.0)
# ---- bell ----
RING = (-9.0, -1.0, 38.0, 57.0)  # z range, inner D, outer D
MOUTH_Z, MOUTH_D, WALL = -50.0, 70.0, 2.4
SLOT_W = 6.0
INSERT_D, INSERT_DEPTH = 4.4, 7.0


def make_hub():
    body = cyl(0, 0, NECK_BOTTOM, FLANGE[0], NECK_D)
    bool_(body, cyl(0, 0, FLANGE[0], FLANGE[1], FLANGE[2]), UNION)
    bool_(body, cyl(0, 0, BASKET[0], BASKET[1] + 0.01, BASKET[2]), UNION)
    ring = cyl(0, 0, GROOVE[0], GROOVE[1], NECK_D + 2)
    bool_(ring, cyl(0, 0, GROOVE[0] - 1, GROOVE[1] + 1, GROOVE[2]), DIFF)
    bool_(body, ring, DIFF)
    bool_(body, get_snap(), UNION)
    for seg in tube_path(BEND_D):
        bool_(body, seg, DIFF)
    bool_(body, cyl(0, 0, CHAMBER[1] - 0.01, CHAMBER[1] + SEAL_L, SEAL_D), DIFF)    # squeeze seal
    bool_(body, cyl(0, 0, CHAMBER[0], CHAMBER[1], CHAMBER[2]), DIFF)               # basket inside
    bool_(body, cylx(NECK_D / 2 - 2.0, NECK_D / 2 + 1, 0, TUBE_Z, 7.0), DIFF)      # sealant counterbore
    # basket holes: 3 rows x 8 radial, 4 in the floor
    for zz in (-31.5, -35.0, -38.5):
        for k in range(8):
            a = math.radians(k * 45 + (22.5 if zz == -35.0 else 0))
            bool_(body, tb.createCylinderOrCone(P(0, 0, zz), 0.1, P(12 * math.cos(a), 12 * math.sin(a), zz), 0.1), DIFF)
    for k in range(4):
        a = math.radians(k * 90 + 45)
        bool_(body, cyl(3.5 * math.cos(a), 3.5 * math.sin(a), BASKET[0] - 1, CHAMBER[0] + 0.5, 2.0), DIFF)
    # flange: M3 clearance holes + head counterbores
    for ang in SCREW_ANG:
        a = math.radians(ang)
        x, y = SCREW_R * math.cos(a), SCREW_R * math.sin(a)
        bool_(body, cyl(x, y, FLANGE[0] - 1, FLANGE[1] + 1, 3.4), DIFF)
        bool_(body, cyl(x, y, FLANGE[1] - 1.2, FLANGE[1] + 1, 6.0), DIFF)
    return body


def _cone(z0, z1, r0, r1):
    return tb.createCylinderOrCone(P(0, 0, z0), r0 / 10, P(0, 0, z1), r1 / 10)


def make_bell():
    ri_top, ri_mouth = RING[2] / 2, MOUTH_D / 2
    bell = cyl(0, 0, RING[0], RING[1], RING[3])
    bool_(bell, _cone(MOUTH_Z, RING[0] + 0.01, ri_mouth + WALL, ri_top + WALL), UNION)
    bool_(bell, cyl(0, 0, RING[0] - 1, RING[1] + 1, RING[2]), DIFF)
    bool_(bell, _cone(MOUTH_Z - 0.01, RING[0] + 0.02, ri_mouth, ri_top), DIFF)
    # rounded bead on the mouth so the balloon is not cut
    rb = WALL / 2 + 0.6
    for k in range(48):
        a = math.radians(k * 7.5)
        bool_(bell, tb.createSphere(P((ri_mouth + WALL / 2) * math.cos(a), (ri_mouth + WALL / 2) * math.sin(a), MOUTH_Z), rb / 10), UNION)
    for k in range(48):
        a0, a1 = math.radians(k * 7.5), math.radians((k + 1) * 7.5)
        r = ri_mouth + WALL / 2
        bool_(bell, tb.createCylinderOrCone(P(r * math.cos(a0), r * math.sin(a0), MOUTH_Z), rb / 10,
                                            P(r * math.cos(a1), r * math.sin(a1), MOUTH_Z), rb / 10), UNION)
    bool_(bell, cyl(0, 0, MOUTH_Z - 5, MOUTH_Z, ri_mouth + WALL + 5), DIFF)        # flat underside to print on
    # U-slot for the tube (+X), open at the top
    bool_(bell, obox((RING[2] / 2 + RING[3] / 2) / 2 + 2, 0, (RING[1] + TUBE_Z - SLOT_W / 2) / 2 + 0.5, 1, 0,
                     (RING[3] - RING[2]) / 2 + 6, SLOT_W, RING[1] - TUBE_Z + SLOT_W / 2 + 1), DIFF)
    bool_(bell, cylx(RING[2] / 2 - 1, RING[3] / 2 + 2, 0, TUBE_Z, SLOT_W), DIFF)
    # heat-set insert holes from the top face
    for ang in SCREW_ANG:
        a = math.radians(ang)
        bool_(bell, cyl(SCREW_R * math.cos(a), SCREW_R * math.sin(a), RING[1] - INSERT_DEPTH, RING[1] + 1, INSERT_D), DIFF)
    return bell


def build_jamming(dx=-110.0, dz=-40.0):
    d = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    occ = _new_comp(d.rootComponent, COMP_JAM)
    dy = -MOUTH_Z + 0.0
    _add(occ.component, d, [('Than jamming (in PETG)', _y_up(make_hub(), dx, dy, dz)),
                            ('Chuong jamming (in PETG)', _y_up(make_bell(), dx, dy, dz)),
                            ('Ong silicone 3x5 (mo phong, khong in)', _y_up(tube_model(), dx, dy, dz))])
    print('built jamming')
