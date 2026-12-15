# Origami "magic-ball" gripper for the robot arm (Li et al., ICRA 2019, scaled 0.72).
# Builds two components in the ACTIVE design:
#   1. "Magic ball - tam gap": the flat crease sheet, split in 2 halves (fits a 256 mm bed).
#      Bottom layer CREASE_T (1 print layer) everywhere = hinges; panels add PANEL_T on top.
#   2. "Magic ball - than gripper": connector body with the Multiboard snap copied from
#      FULL ASSEMBLE > Dau hut J5 luon ong > Platform snap dau hut, a hose barb, balloon groove,
#      air holes and a base disc that stops the skeleton collar.
# Run build() to (re)create, check() to measure. Units in code: mm, converted to cm for the API.
import math
import adsk.core, adsk.fusion

# ---------------- parameters (mm) ----------------
A = 21.75          # waterbomb unit square side (paper: 30 mm, scale 0.72)
COLS = 16          # columns around the tube (paper: 16)
ROWS = 5           # rows high (paper: 5)
HALF_COLS = 8      # columns per printed half
CREASE_T = 0.2     # hinge thickness = 1 layer @0.2
PANEL_T = 0.2      # extra panel thickness = 1 more layer (panel total 0.4)
CREASE_W = 1.0     # hinge gap width
HOLE_D = 1.5       # stress-relief hole at crease vertices
TAB_W = 5.0        # glue tab on the left end of each half (plain, no creases)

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
    """All crease segments (x0,y0,x1,y1) of the full tube pattern clipped to [x_lo, x_hi]."""
    segs = []
    H = ROWS * A
    for r in range(1, ROWS):                       # horizontal row lines (not the sheet edges)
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
    pts = set()
    for r in range(ROWS + 1):
        for k in range(-2, 2 * COLS + 4):
            for off in (0, A / 2):
                x = off + k * A / 2
                if x_lo + 1 < x < x_hi - 1 and 0 < r < ROWS:
                    pts.add((round(x, 3), round(r * A, 3)))
    for r in range(ROWS):
        off = (r % 2) * A / 2
        for k in range(-2, COLS + 2):
            x = off + k * A + A / 2
            if x_lo + 1 < x < x_hi - 1:
                pts.add((round(x, 3), round(r * A + A / 2, 3)))
    return sorted(pts)


def make_half(idx):
    """Half idx (0/1) covers columns [idx*HALF_COLS, (idx+1)*HALF_COLS) plus a glue tab on its left."""
    x_lo = idx * HALF_COLS * A
    x_hi = x_lo + HALF_COLS * A
    H = ROWS * A
    t_total = CREASE_T + PANEL_T
    base = obox((x_lo - TAB_W + x_hi) / 2, H / 2, CREASE_T / 2, 1, 0, x_hi - x_lo + TAB_W, H, CREASE_T)
    panel = obox((x_lo + x_hi) / 2, H / 2, CREASE_T + PANEL_T / 2, 1, 0, x_hi - x_lo, H, PANEL_T)
    tab = obox(x_lo - TAB_W / 2, H / 2, CREASE_T + PANEL_T / 2, 1, 0, TAB_W, H, PANEL_T)
    for (ax, ay, bx, by) in crease_segments(x_lo, x_hi):
        L = math.hypot(bx - ax, by - ay) + CREASE_W
        cut = obox((ax + bx) / 2, (ay + by) / 2, CREASE_T + PANEL_T / 2, bx - ax, by - ay, L, CREASE_W, PANEL_T + 0.2)
        bool_(panel, cut, DIFF)
    bool_(panel, base, UNION)
    bool_(panel, tab, UNION)
    for (x, y) in vertices(x_lo, x_hi):
        bool_(panel, cyl(x, y, -0.5, t_total + 0.5, HOLE_D), DIFF)
    # shift so each half starts at its own origin (tab at x=0), halves side by side in +y
    m = adsk.core.Matrix3D.create()
    m.translation = V((-x_lo + TAB_W) / 10, idx * (H + 10) / 10, 0)
    tb.transform(panel, m)
    return panel


# ---------------- gripper connector body ----------------
NECK_D = 26.0
TOP_Z = 2.0            # snap is embedded 2 mm (as in the suction head)
BARB_Z = -2.0
GROOVE = (-10.0, -7.0, 23.0)   # z range and core diameter of the balloon zip-tie groove
AIR_Z = -14.0
COLLAR = (-28.0, -16.0)        # where the gathered top row of the skeleton sits (glue / zip tie)
BASE = (-33.0, -28.0, 34.0)    # base disc z range and diameter (stops the skeleton)
CHAMBER = (-31.0, -27.5, 7.0)  # air chamber under the tube end: z range, diameter
FLOOR_Z = -31.0                # solid flat bottom below (balloon tip is stuck here)
OUTLET_Z, OUTLET_D = -29.5, 2.0  # 4 radial outlets through the base rim, into the space between skin layers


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
    body = cyl(0, 0, BASE[1], TOP_Z, NECK_D)
    bool_(body, cyl(0, 0, BASE[0], BASE[1], BASE[2]), UNION)
    # balloon groove
    ring = cyl(0, 0, GROOVE[0], GROOVE[1], NECK_D + 2)
    bool_(ring, cyl(0, 0, GROOVE[0] - 1, GROOVE[1] + 1, GROOVE[2]), DIFF)
    bool_(body, ring, DIFF)
    # Tube channel: the silicone tube 3x5 itself runs through the body (as in suction head v3),
    # so the only air path is the tube; it ends in a chamber in the base, inside the balloon.
    # Side entry (+X) above the balloon groove -> R10 bend -> straight down the axis.
    bool_(body, get_snap(), UNION)          # snap first, so the channel is cut through its embedded part
    for seg in tube_path(BEND_D):
        bool_(body, seg, DIFF)
    # sealing section: last SEAL_L mm above the chamber squeezes the tube (no gap to leak along)
    bool_(body, cyl(0, 0, CHAMBER[1] - 0.01, CHAMBER[1] + SEAL_L, SEAL_D), DIFF)
    # air chamber (tube end stops on its roof) + 4 radial outlets through the base rim
    bool_(body, cyl(0, 0, CHAMBER[0], CHAMBER[1], CHAMBER[2]), DIFF)
    for ang in (45, 135, 225, 315):
        a = math.radians(ang)
        bool_(body, tb.createCylinderOrCone(P(0, 0, OUTLET_Z), OUTLET_D / 20, P(20 * math.cos(a), 20 * math.sin(a), OUTLET_Z), OUTLET_D / 20), DIFF)
    # counterbore at the entry for a ring of silicone sealant / CA
    bool_(body, cylx(NECK_D / 2 - 2.0, NECK_D / 2 + 1, 0, TUBE_Z, 7.0), DIFF)
    return body


TUBE_Z = -2.0      # tube centre height at the side entry (above the groove at -7..-10)
BEND_R = 10.0      # bend radius on the tube centreline (same as suction head v3)
BEND_D = 5.6       # loose channel along the bend so the tube can be pushed through
SEAL_D = 4.7       # tight bore at the exit: tube OD 5.0 is squeezed 0.3 mm -> seals
SEAL_L = 8.0


def tube_path(dia, steps=14):
    """Channel solids: horizontal entry from the side to x = BEND_R, R10 arc, vertical to the bottom."""
    out = [cylx(BEND_R, NECK_D / 2 + 1, 0, TUBE_Z, dia)]
    cz = TUBE_Z - BEND_R
    pts = []
    for i in range(steps + 1):
        t = math.pi / 2 * i / steps
        pts.append((BEND_R - BEND_R * math.sin(t), cz + BEND_R * math.cos(t)))
    for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
        out.append(tb.createCylinderOrCone(P(x0, 0, z0), dia / 20, P(x1, 0, z1), dia / 20))
        out.append(tb.createSphere(P(x1, 0, z1), dia / 20))
    out.append(cyl(0, 0, CHAMBER[1] + SEAL_L, cz, dia))    # loose part stops where the seal starts
    return out


def tube_model():
    """Silicone tube 3x5 (visual check only): entry stub, bend, straight run, 10 mm past the base."""
    segs = []
    for d_, sign in ((5.0, 1),):
        cz = TUBE_Z - BEND_R
        b = cylx(BEND_R, NECK_D / 2 + 15, 0, TUBE_Z, d_)
        pts = [(BEND_R - BEND_R * math.sin(math.pi / 2 * i / 14), cz + BEND_R * math.cos(math.pi / 2 * i / 14)) for i in range(15)]
        for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
            bool_(b, tb.createCylinderOrCone(P(x0, 0, z0), d_ / 20, P(x1, 0, z1), d_ / 20), UNION)
            bool_(b, tb.createSphere(P(x1, 0, z1), d_ / 20), UNION)
        bool_(b, cyl(0, 0, CHAMBER[1], cz, d_), UNION)        # tube end sits on the chamber roof
        segs.append(b)
    return segs[0]


TUBE_OUT = 0.0     # tube no longer sticks out: it ends inside the body above the air chamber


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
    _add(o1.component, d, [('Nua A (in TPU)', _y_up(make_half(0))), ('Nua B (in TPU)', _y_up(make_half(1)))])
    o2 = _new_comp(root, COMP_BODY)
    # gripper stands snap-up, beside the sheets (its base disc on the ground plane)
    _add(o2.component, d, [('Than gripper (in PETG)', _y_up(make_body(), -40.0, -BASE[0] + TUBE_OUT, -40.0)),
                           ('Ong silicone 3x5 (mo phong, khong in)', _y_up(tube_model(), -40.0, -BASE[0] + TUBE_OUT, -40.0))])
    print('built')


def check():
    d = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    root = d.rootComponent
    for o in root.occurrences:
        for b in o.bRepBodies:
            bb = b.boundingBox
            print(o.component.name, '|', b.name, '| %.2f x %.2f x %.2f mm' % ((bb.maxPoint.x - bb.minPoint.x) * 10, (bb.maxPoint.y - bb.minPoint.y) * 10, (bb.maxPoint.z - bb.minPoint.z) * 10),
                  '| vol %.0f mm3' % (b.volume * 1000), '| solid', b.isSolid, '| lumps', b.lumps.count)
