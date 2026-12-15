# Origami "magic-ball" gripper v2 for the robot arm (Li et al., ICRA 2019), sized for a 10" latex balloon.
# Builds two components in the ACTIVE design:
#   1. "Magic ball - tam gap": the flat crease sheet, ONE piece (fits a 256 mm bed) with a creased overlap.
#      3 print layers of 0.2: bottom panels (gapped at creases) / continuous hinge / top panels (gapped).
#   2. "Magic ball - than gripper": connector body with the Multiboard snap copied from
#      FULL ASSEMBLE > Dau hut J5 luon ong > Platform snap dau hut, silicone tube pushed through,
#      outer-skin groove, pin ring holding the frame top, lower disc with the inner-skin groove + air grooves.
# v4 (review round 3): 4 rows + 4 mm top tab (5th row hit the neck clamp), disc D20 / inner groove D17,
#      domed pins to r18.5 (wrap one turn of thread round the pins outside the sheet), seam-edge half holes.
# v3 (review round 2): 14 columns (bell clears tray neighbours), pin ring instead of a gathered collar,
#      balloon tip cut off and clamped on the lower disc (sets skin length, no glue), panels trimmed at the ends.
#      Slicer: set solid-infill direction 22.5 deg so no crease runs along the hinge layer's beads.
# Why v2 (review 15/12): at A = 21.75 the bell needs ~240 mm of skin girth and ~255 mm of double-layer length;
# a 10" balloon has ~175 / ~200 mm. A = 15 needs ~156 / ~178 mm. The egg (D49) is left to the suction cup.
# Run build() to (re)create, check() to measure. Units in code: mm, converted to cm for the API.
import math
import adsk.core, adsk.fusion

# ---------------- parameters (mm) ----------------
A = 15.0           # waterbomb unit square side (paper: 30 mm)
COLS = 14          # columns around (paper: 16). 14 keeps the rest bell <= ~D44 so it clears tray neighbours (pitch 36.6)
ROWS = 4           # rows of squares (paper: 5). v4: the 5th row hit the neck/skin clamp; frame is held on line y = ROWS*A
TOP_TAB = 4.0      # plain strip above the pin line y = ROWS*A (no creases)
LAYER = 0.2        # print layer height
GAP = 1.6          # panel gap over each crease, both faces (fold limit ~139 deg)
HOLE_D = 2.0       # stress-relief hole at crease vertices (also pin holes for the seam)
PANEL_EDGE = 1.5   # no panel within this of the sheet ends (avoids slivers)
OVERLAP = A / 2 + 2.0  # creased overlap at the seam: the x = A/2 hole line exists on BOTH ends -> 7 pin holes line up

SNAP_DOC = 'FULL ASSEMBLE'
SNAP_COMP = 'Platform snap dau hut'
# snap axis in FULL ASSEMBLE is world X; its mating face (glued into the head) is at x = 77.40,
# the free end at 69.45, centre y = 342.0, z = 0.1. We map it to point +Z with mating face at z = 0.
SNAP_FACE_X, SNAP_CY, SNAP_CZ = 77.40, 342.0, 0.1

COMP_SHEET = 'Magic ball - tam gap'
COMP_BODY = 'Magic ball - than gripper'

tb = adsk.fusion.TemporaryBRepManager.get()
P = lambda x, y, z: adsk.core.Point3D.create(x / 10, y / 10, z / 10)
V = lambda x, y, z: adsk.core.Vector3D.create(x, y, z)


def obox(cx, cy, cz, dx, dy, length, width, height):
    """Oriented box centred at (cx,cy,cz) mm, long axis along (dx,dy) in XY."""
    n = math.hypot(dx, dy)
    ld = V(dx / n, dy / n, 0)
    wd = V(-dy / n, dx / n, 0)
    ob = adsk.core.OrientedBoundingBox3D.create(P(cx, cy, cz), ld, wd, length / 10, width / 10, height / 10)
    return tb.createBox(ob)


def cyl(x, y, z0, z1, d):
    return tb.createCylinderOrCone(P(x, y, z0), d / 20, P(x, y, z1), d / 20)


def cylx(x0, x1, y, z, d0, d1=None):
    return tb.createCylinderOrCone(P(x0, y, z), d0 / 20, P(x1, y, z), (d1 if d1 else d0) / 20)


def bool_(a, b, op):
    tb.booleanOperation(a, b, op)
    return a

UNION = adsk.fusion.BooleanTypes.UnionBooleanType
DIFF = adsk.fusion.BooleanTypes.DifferenceBooleanType


# ---------------- crease geometry ----------------
def crease_segments(x_lo, x_hi):
    """All crease segments (x0,y0,x1,y1) of the periodic tube pattern clipped to [x_lo, x_hi]."""
    segs = []
    for r in range(1, ROWS + 1):                   # horizontal row lines incl. the pin line under the top tab
        segs.append((x_lo, r * A, x_hi, r * A))
    for r in range(ROWS):
        y0, y1 = r * A, (r + 1) * A
        off = (r % 2) * A / 2
        k0 = math.floor((x_lo - off) / A) - 1
        k1 = math.ceil((x_hi - off) / A) + 1
        for k in range(k0, k1 + 1):
            sx = off + k * A
            for vx in (sx, sx + A / 2):            # square edge and vertical symmetry axis
                if x_lo < vx < x_hi:
                    segs.append((vx, y0, vx, y1))
            for (ax, ay, bx, by) in ((sx, y0, sx + A, y1), (sx + A, y0, sx, y1)):  # diagonals
                c = clip(ax, ay, bx, by, x_lo, x_hi)
                if c:
                    segs.append(c)
    return segs


def clip(ax, ay, bx, by, x_lo, x_hi):
    if max(ax, bx) <= x_lo or min(ax, bx) >= x_hi:
        return None
    def at(x):
        t = (x - ax) / (bx - ax)
        return ay + t * (by - ay)
    if ax > bx:
        ax, ay, bx, by = bx, by, ax, ay
    if ax < x_lo:
        ax, ay = x_lo, at(x_lo)
    if bx > x_hi:
        bx, by = x_hi, at(x_hi)
    if bx - ax < 0.5:
        return None
    return (ax, ay, bx, by)


def vertices(x_lo, x_hi):
    """Crease vertices strictly inside the sheet (edge vertices would cut the outline)."""
    pts = set()
    for r in range(1, ROWS + 1):
        for k in range(-2, 4 * COLS + 4):
            x = k * A / 2
            if x_lo + 1 < x < x_hi - 1:
                pts.add((round(x, 3), round(r * A, 3)))
    for r in range(ROWS):
        off = (r % 2) * A / 2
        for k in range(-2, COLS + 3):
            x = off + k * A + A / 2
            if x_lo + 1 < x < x_hi - 1:
                pts.add((round(x, 3), round(r * A + A / 2, 3)))
    return sorted(pts)


def make_sheet():
    """One piece: COLS*A around + OVERLAP (the overlap repeats the first half-column, holes line up)."""
    x_lo, x_hi = 0.0, COLS * A + OVERLAP
    H = ROWS * A + TOP_TAB
    L = x_hi - x_lo
    sheet = obox(L / 2, H / 2, LAYER * 1.5, 1, 0, L, H, LAYER)            # continuous hinge layer
    for z in (LAYER * 0.5, LAYER * 2.5):                                    # bottom / top panel layers
        panel = obox(L / 2, H / 2, z, 1, 0, L - 2 * PANEL_EDGE, H, LAYER)
        for (ax, ay, bx, by) in crease_segments(x_lo, x_hi):
            ln = math.hypot(bx - ax, by - ay) + GAP
            bool_(panel, obox((ax + bx) / 2, (ay + by) / 2, z, bx - ax, by - ay, ln, GAP, LAYER + 0.1), DIFF)
        bool_(sheet, panel, UNION)
    for (x, y) in vertices(x_lo, x_hi):
        bool_(sheet, cyl(x, y, -0.5, 3 * LAYER + 0.5, HOLE_D), DIFF)
    for r in range(1, ROWS + 1):                   # half-hole notches at the seam edge x = 0 (pin / seam line)
        bool_(sheet, cyl(0, r * A, -0.5, 3 * LAYER + 0.5, HOLE_D), DIFF)
    return sheet


# ---------------- gripper connector body ----------------
NECK_D = 26.0
TOP_Z = 2.0            # snap is embedded 2 mm (as in the suction head)
GROOVE = (-11.0, -7.0, 23.0)   # outer skin (balloon neck) tie groove: z range, root D (4 mm: washer + tie)
NECK_BOTTOM = -14.0
PIN_RING = (-18.0, NECK_BOTTOM, 30.0)  # ring holding the frame at its natural top diameter
PIN_Z, PIN_D, PIN_TIP_R = -16.0, 1.6, 18.5  # COLS radial pins (domed tips) through the holes of line y = ROWS*A
DISC = (-34.0, -18.0, 20.0)    # lower body: z range, D (thin: frame vertices fold inward here). Inner skin clamp
INNER_GROOVE = (-31.0, -27.0, 17.0)  # inner skin groove: z range, root D (rubber band / O-ring)
SHOULDER = (-22.0, -21.0, 3.2)  # tube end stops on this step (cannot be pushed onto the floor)
CHAMBER = (-26.0, -22.0, 7.0)  # air chamber below the shoulder
OUTLET_Z, OUTLET_D = -24.0, 2.0  # 4 radial outlets, between the two skin clamps (space with the frame)
OUTLET_ANG = (45, 135, 225, 315)
AX_GROOVE = (1.5, 1.0)         # axial air grooves (width, depth) on the disc between pin ring and inner groove
TUBE_Z = -2.0      # tube centre height at the side entry (above the groove at -7..-10)
BEND_R = 10.0      # bend radius on the tube centreline (same as suction head v3)
BEND_D = 5.8       # loose channel (owner 16/12: tube 3x5 in a D5.7-5.9 hole, sealed with glue / balloon)
SEAL_D = 5.8       # no squeeze seal any more: same loose bore down to the shoulder
SEAL_L = 8.0
TUBE_OUT = 0.0     # tube ends inside the body, on the shoulder


def get_snap():
    app = adsk.core.Application.get()
    doc = [app.documents.item(i) for i in range(app.documents.count) if app.documents.item(i).name == SNAP_DOC][0]
    fd = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
    occ = [o for o in fd.rootComponent.allOccurrences if o.component.name == SNAP_COMP][0]
    s = tb.copy(occ.component.bRepBodies.item(0))
    tb.transform(s, occ.transform2)              # native -> FULL ASSEMBLE world
    m = adsk.core.Matrix3D.create()
    # old x -> -Z, old y -> +X, old z -> -Y  (proper rotation), then translate
    vals = [[0, 1, 0, -SNAP_CY / 10],
            [0, 0, -1, SNAP_CZ / 10],
            [-1, 0, 0, SNAP_FACE_X / 10],
            [0, 0, 0, 1]]
    for r in range(4):
        for c in range(4):
            m.setCell(r, c, vals[r][c])
    tb.transform(s, m)
    return s


def make_body():
    body = cyl(0, 0, NECK_BOTTOM, TOP_Z, NECK_D)
    bool_(body, cyl(0, 0, PIN_RING[0], PIN_RING[1] + 0.01, PIN_RING[2]), UNION)
    bool_(body, cyl(0, 0, DISC[0], DISC[1] + 0.01, DISC[2]), UNION)
    for g in (GROOVE + (NECK_D,), INNER_GROOVE + (DISC[2],)):
        ring = cyl(0, 0, g[0], g[1], g[3] + 2)
        bool_(ring, cyl(0, 0, g[0] - 1, g[1] + 1, g[2]), DIFF)
        bool_(body, ring, DIFF)
    for k in range(COLS):                    # radial pins, one per column (x = k*A on the row line y = 4A)
        a = math.radians(k * 360.0 / COLS)
        bool_(body, tb.createCylinderOrCone(P((PIN_RING[2] / 2 - 1) * math.cos(a), (PIN_RING[2] / 2 - 1) * math.sin(a), PIN_Z),
                                            PIN_D / 20, P((PIN_TIP_R - PIN_D / 2) * math.cos(a), (PIN_TIP_R - PIN_D / 2) * math.sin(a), PIN_Z), PIN_D / 20), UNION)
        bool_(body, tb.createSphere(P((PIN_TIP_R - PIN_D / 2) * math.cos(a), (PIN_TIP_R - PIN_D / 2) * math.sin(a), PIN_Z), PIN_D / 20), UNION)
    bool_(body, get_snap(), UNION)          # snap first, so the channel is cut through its embedded part
    for seg in tube_path(BEND_D):
        bool_(body, seg, DIFF)
    bool_(body, cyl(0, 0, SHOULDER[1] - 0.01, SHOULDER[1] + SEAL_L, SEAL_D), DIFF)
    bool_(body, cyl(0, 0, SHOULDER[0] - 0.01, SHOULDER[1] + 0.01, SHOULDER[2]), DIFF)
    bool_(body, cyl(0, 0, CHAMBER[0], CHAMBER[1], CHAMBER[2]), DIFF)
    gw, gd = AX_GROOVE
    for ang in OUTLET_ANG:
        a = math.radians(ang + 360.0 / COLS / 2)       # between pins
        c, s = math.cos(a), math.sin(a)
        bool_(body, tb.createCylinderOrCone(P(0, 0, OUTLET_Z), OUTLET_D / 20, P(16 * c, 16 * s, OUTLET_Z), OUTLET_D / 20), DIFF)
        z0, z1 = INNER_GROOVE[1] + 0.5, DISC[1] - 0.1
        rc = DISC[2] / 2 - gd / 2 + 0.25
        bool_(body, obox(rc * c, rc * s, (z0 + z1) / 2, c, s, gd + 0.5, gw, z1 - z0), DIFF)
    bool_(body, cylx(NECK_D / 2 - 2.0, NECK_D / 2 + 1, 0, TUBE_Z, 7.0), DIFF)   # sealant counterbore
    return body

def tube_path(dia, steps=14):
    """Channel solids: horizontal entry from the side to x = BEND_R, R10 arc, vertical down to the seal."""
    out = [cylx(BEND_R, NECK_D / 2 + 1, 0, TUBE_Z, dia)]
    cz = TUBE_Z - BEND_R
    pts = []
    for i in range(steps + 1):
        t = math.pi / 2 * i / steps
        pts.append((BEND_R - BEND_R * math.sin(t), cz + BEND_R * math.cos(t)))
    for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
        out.append(tb.createCylinderOrCone(P(x0, 0, z0), dia / 20, P(x1, 0, z1), dia / 20))
        out.append(tb.createSphere(P(x1, 0, z1), dia / 20))
    out.append(cyl(0, 0, _seal_top(), cz, dia))           # loose part stops where the seal starts
    return out


def _seal_top():
    return SHOULDER[1] + SEAL_L


def tube_model():
    """Silicone tube 3x5 (visual check only): entry stub, bend, straight run down to its stop."""
    d_ = 5.0
    cz = TUBE_Z - BEND_R
    b = cylx(BEND_R, NECK_D / 2 + 15, 0, TUBE_Z, d_)
    pts = [(BEND_R - BEND_R * math.sin(math.pi / 2 * i / 14), cz + BEND_R * math.cos(math.pi / 2 * i / 14)) for i in range(15)]
    for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
        bool_(b, tb.createCylinderOrCone(P(x0, 0, z0), d_ / 20, P(x1, 0, z1), d_ / 20), UNION)
        bool_(b, tb.createSphere(P(x1, 0, z1), d_ / 20), UNION)
    bool_(b, cyl(0, 0, _seal_top() - SEAL_L, cz, d_), UNION)
    return b


def _new_comp(root, name):
    for i in range(root.occurrences.count - 1, -1, -1):
        if root.occurrences.item(i).component.name == name:
            root.occurrences.item(i).deleteMe()
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


def _add(comp, d, items):
    parametric = d.designType == adsk.fusion.DesignTypes.ParametricDesignType
    bf = comp.features.baseFeatures.add() if parametric else None
    if bf:
        bf.startEdit()
    for name, b in items:
        nb = comp.bRepBodies.add(b, bf) if bf else comp.bRepBodies.add(b)
        nb.name = name
    if bf:
        bf.finishEdit()
        bf.name = 'Claude ' + comp.name
    # names given inside the base-feature edit do not always stick: set them again
    for (name, _), nb in zip(items, comp.bRepBodies):
        nb.name = name


def _y_up(b, dx=0.0, dy=0.0, dz=0.0):
    """Model is built Z-up; Fusion's default view is Y-up: rotate -90 deg about X, then move (mm)."""
    m = adsk.core.Matrix3D.create()
    m.setToRotation(-math.pi / 2, V(1, 0, 0), P(0, 0, 0))
    m.translation = V(dx / 10, dy / 10, dz / 10)
    tb.transform(b, m)
    return b


def build():
    d = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    root = d.rootComponent
    o1 = _new_comp(root, COMP_SHEET)
    _add(o1.component, d, [('Tam gap 1 manh (in TPU 90A)', _y_up(make_sheet()))])
    o2 = _new_comp(root, COMP_BODY)
    # gripper stands snap-up, beside the sheet (its base disc on the ground plane)
    _add(o2.component, d, [('Than gripper (in PETG)', _y_up(make_body(), -40.0, -DISC[0], -40.0)),
                           ('Ong silicone 3x5 (mo phong, khong in)', _y_up(tube_model(), -40.0, -DISC[0], -40.0))])
    print('built')


def check():
    d = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    root = d.rootComponent
    for o in root.occurrences:
        for b in o.bRepBodies:
            bb = b.boundingBox
            print(o.component.name, '|', b.name, '| %.2f x %.2f x %.2f mm' % ((bb.maxPoint.x - bb.minPoint.x) * 10, (bb.maxPoint.y - bb.minPoint.y) * 10, (bb.maxPoint.z - bb.minPoint.z) * 10),
                  '| vol %.0f mm3' % (b.volume * 1000), '| solid', b.isSolid, '| lumps', b.lumps.count)
