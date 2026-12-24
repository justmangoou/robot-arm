# Star-pleat gripper (23/12, owner's idea; analysis + dimensions: star_gripper_spec.md).
#   CAGE (TPU 90A, one piece): 16 vertical pleats, roof on top, 16 lugs + pegs at the lip. Sits INSIDE an 18" balloon.
#   HUB (PETG): Multiboard snap, tube bend, balloon zip groove, 3 x M3 heat-set holes. WASHER (PETG) clamps the roof.
#   CLIPS (PETG): one ring per peg, traps the latex on the shank.
#   The film belt round the crests is optional and never printed: it is only drawn as a hidden reference body.
# Frame: snap mating face z = 0, +Z up to the robot, tube exits +X, lip at z = -75. Units: mm.
#
# Corrections to the spec (search "FIX"):
#   FIX1 tube axis z -5 -> -4.3: at -5 the bore was only ~1.1 mm and the counterbore 0.8 mm from the zip groove.
#   FIX2 washer: two full-depth slots from the same hole to the rim cut the washer in two; the second one is now a
#        1.0 deep channel on the roof side (latex cannot be sucked into it).
#   FIX3 lug cone tip D0.8 -> D1.2: a D0.8 tip hung in the air 0.08 mm from the wall.
#   FIX4 peg tip cone -> dome through the same two circles (no sharp edge on the latex).
#   REV (review round 1): 16 extra air holes under the belt zone; countersunk
#        screws in a 2.4 washer; screws at r 8.4 (at r 9 the D6.4 countersink broke through the eased washer rim);
#        cage turned 11.25 deg on the hub so that a ROOT lies on the tube axis (see S_PHI).
#   REV2 (review round 2): bigger peg head D4.4 + C-clips pushed on from the side (they never pass over the head);
#        lower air holes moved to 3.2 from the crest. The review asked for the slot to face OUTWARD and for the clip to
#        be pushed in FROM OUTSIDE; that cannot be done (the closed back meets the shank first), so the slot faces the axis.
#   FIX5 the snap is copied from the v5 inner part already in 'test' when FULL ASSEMBLE is not open.
import math
import adsk.core, adsk.fusion

exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_jamming_v5.py', encoding='utf-8').read(), globals())

INTER = adsk.fusion.BooleanTypes.IntersectionBooleanType

# ---------------- cage ----------------
S_N = 16                       # pleats
S_RR, S_RC = 27.5, 35.0        # centre-line root / crest radius on the skirt
S_T = 1.26                     # wall normal to the panel (3 lines x 0.42)
S_HALF = math.pi / S_N
S_L = math.sqrt(S_RR ** 2 + S_RC ** 2 - 2 * S_RR * S_RC * math.cos(S_HALF))     # panel length
S_D = S_RR * S_RC * math.sin(S_HALF) / S_L                                       # panel distance from the axis
S_OUT, S_IN = 1 + S_T / 2 / S_D, 1 - S_T / 2 / S_D                               # polygon scales of the two skins
S_K = 36.87                    # shoulder: scale = (z0 - z) / S_K
S_ZO, S_ZI = -2.78, -5.48      # z0 of the outer / inner skin
S_TOP, S_ROOF, S_LIP = -21.0, -23.0, -75.0
S_ROOF_D = 31.0
LUG_R, LUG_D, LUG_TIP_D = 33.0, 4.6, 1.2          # FIX3 (spec tip 0.8)
LUG_Z = (-71.0, -67.0)         # cylinder top, cone tip
PEG_SHANK, PEG_HEAD = 2.7, 4.4
PEG_Z = (-77.2, -78.1, -78.4, -79.2)              # shank end, head full, head end, tip
AIR_N, AIR_D, AIR_Z, AIR_A = 8, 3.0, -30.0, 5.625
AIR2_D, AIR2_Z, AIR2_S = 2.5, -50.0, 3.2          # one per outer groove: D, z, distance from the crest along the panel
# Cage phase on the hub (deg). The nearest triangle corner is seen from the egg at 180 +/- 19.74 deg from the tray's long
# axis; the sign depends on which side the triangle apex points to. Pleats repeat every 22.5 deg, so this is
# -/+ 2.76 deg. A root at 0 deg is within 2.76 deg of the corner for BOTH signs. Turning tray, tube or snap by 45, 90 or
# 180 deg changes nothing (multiples of 22.5). Condition: tube (+X) parallel or square to the tray's long axis.
S_PHI = 180.0 / S_N

# ---------------- clip ----------------
CLIP_OD, CLIP_ID, CLIP_H, CLIP_C = 6.4, 3.2, 1.6, 0.3
CLIP_SLOT, CLIP_R = 0.6, 0.4   # slot width = bore - CLIP_SLOT; radius of the slot corners
CLIP_TEST = (3.0, 3.2, 3.4, 3.6)                  # graded test clips, marked with 1, 2, 3, 4 raised ribs
LATEX = 0.25
CLIP_Z = -75.35                # top face of a fitted clip
CLIP_SPARE = 4

# ---------------- hub ----------------
H_D = 32.0
H_GROOVE = (-9.3, -16.8, 28.0)
H_FLANGE = -18.8
H_TUBE_Z = -4.3                # FIX1 (spec -5)
H_TUBE_X, H_BEND_R, H_BORE = 7.6, 8.0, 5.8
H_STOP, H_EXIT_D = -19.0, 4.0
H_CBORE = (7.0, 3.0)
SCREW_R, SCREW_A = 8.4, (60, 180, 300)
INSERT_D, INSERT_L = 4.4, 6.0
SCREW_HOLE = 3.4
SCREW_HEAD = 6.0               # M3x8 countersunk (ISO 10642 / DIN 7991), length over the head
CSK_D, W_EASE = 6.4, 0.5       # 90 deg countersink, chamfer on the egg-side edges
W_D, W_Z = 25.0, (-23.0, -25.4)
W_SLOT, W_CH = 2.0, 1.0        # slot width, depth of the roof-side channel (FIX2)
W_SLOT_A = 30.0                # slot directions +/- from +X, starting at the air hole

# ---------------- references ----------------
EGG_R, EGG_H, EGG_TIP = 49.21 / 2, 71.43, -27.3
BELT_Z = (-43.0, -71.0)
CLOSED_RR, CLOSED_RC = 24.4, 32.3                 # centre line when the lip touches the egg

COMP_S1 = 'Star gripper - lap rap'
COMP_S2 = 'Star gripper - mieng thu'
COMP_S3 = 'Star gripper - kep in'
RHO_TPU, RHO_PETG = 1.21, 1.27


# ---------------- solids ----------------
def poly_solid(rings):
    """Closed solid with planar faces: rings = list of (z, [(x, y), ...]) from top to bottom, counter-clockwise."""
    bd = adsk.fusion.BRepBodyDefinition.create()
    sh = bd.lumpDefinitions.add().shellDefinitions.add()
    n = len(rings[0][1])
    pts = [[P(x, y, z) for (x, y) in r] for (z, r) in rings]
    vs = [[bd.createVertexDefinition(p) for p in r] for r in pts]
    edges = {}

    def edge(a, b):
        if (a, b) in edges:
            return edges[(a, b)], False
        if (b, a) in edges:
            return edges[(b, a)], True
        pa, pb = pts[a[0]][a[1]], pts[b[0]][b[1]]
        e = bd.createEdgeDefinitionByCurve(vs[a[0]][a[1]], vs[b[0]][b[1]], adsk.core.Line3D.create(pa, pb))
        edges[(a, b)] = e
        return e, False

    def face(loop):
        q = [pts[i][k] for (i, k) in loop]
        nx = ny = nz = 0.0                          # Newell normal (loop is counter-clockwise seen from outside)
        for a, b in zip(q, q[1:] + q[:1]):
            nx += (a.y - b.y) * (a.z + b.z)
            ny += (a.z - b.z) * (a.x + b.x)
            nz += (a.x - b.x) * (a.y + b.y)
        nv = adsk.core.Vector3D.create(nx, ny, nz)
        nv.normalize()
        f = sh.faceDefinitions.add(adsk.core.Plane.create(q[0], nv), False)
        lp = f.loopDefinitions.add()
        for a, b in zip(loop, loop[1:] + loop[:1]):
            e, opp = edge(a, b)
            lp.bRepCoEdgeDefinitions.add(e, opp)

    face([(0, k) for k in range(n)])                                   # top cap, normal +Z
    for i in range(len(rings) - 1):
        for k in range(n):
            j = (k + 1) % n
            face([(i, k), (i + 1, k), (i + 1, j), (i, j)])
    face([(len(rings) - 1, k) for k in reversed(range(n))])            # bottom cap, normal -Z
    b = bd.createBody()
    if b is None or not b.isSolid:
        raise Exception('poly_solid failed: ' + str(list(bd.outcomeInfo)))
    return b


def star_pts(s, rr=S_RR, rc=S_RC):
    out = []
    for k in range(2 * S_N):
        r = (rc if k % 2 == 0 else rr) * s
        out.append((r * math.cos(k * S_HALF), r * math.sin(k * S_HALF)))
    return out


def star_skin(z0, z_top, z_bot, s_skirt):
    """Pyramid shoulder + prism skirt as one solid (no internal seam)."""
    z_knee = z0 - s_skirt * S_K
    return poly_solid([(z_top, star_pts((z0 - z_top) / S_K)), (z_knee, star_pts(s_skirt)), (z_bot, star_pts(s_skirt))])


def polar(r, deg):
    a = math.radians(deg)
    return r * math.cos(a), r * math.sin(a)


def crest_angles(phi=S_PHI):
    return [k * 360.0 / S_N + phi for k in range(S_N)]


def turn(b, deg):
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(deg), V(0, 0, 1), P(0, 0, 0))
    tb.transform(b, m)
    return b


def panel_hole(k):
    """Centre and outward normal (x, y) of the lower air hole beside crest k, cage frame."""
    a = 2 * k * S_HALF
    ux, uy = (S_RR * math.cos(S_HALF) - S_RC) / S_L, S_RR * math.sin(S_HALF) / S_L
    x, y = S_RC + AIR2_S * ux, AIR2_S * uy
    nx, ny = uy, -ux
    rot = lambda p, q: (p * math.cos(a) - q * math.sin(a), p * math.sin(a) + q * math.cos(a))
    return rot(x, y), rot(nx, ny)


def make_peg(x, y):
    zs_, z1, z2, zt = PEG_Z
    p = cyl(x, y, zs_, S_LIP + 0.5, PEG_SHANK)
    bool_(p, tb.createCylinderOrCone(P(x, y, zs_), PEG_SHANK / 20, P(x, y, z1), PEG_HEAD / 20), UNION)
    bool_(p, cyl(x, y, z2, z1, PEG_HEAD), UNION)
    # FIX4: dome of height (z2 - zt) on the head
    h, r = z2 - zt, PEG_HEAD / 2
    rad = (r * r + h * h) / (2 * h)
    dome = tb.createSphere(P(x, y, zt + rad), rad / 10)
    bool_(dome, cyl(x, y, zt - 1, z2, 2 * rad + 2), INTER)
    bool_(p, dome, UNION)
    return p


def make_cage():
    body = star_skin(S_ZO, S_TOP, S_LIP, S_OUT)
    bool_(body, cyl(0, 0, S_ROOF, S_TOP, S_ROOF_D), UNION)
    bool_(body, star_skin(S_ZI, S_ROOF, S_LIP - 1, S_IN), DIFF)
    for a in crest_angles(0):
        x, y = polar(LUG_R, a)
        lug = cyl(x, y, S_LIP, LUG_Z[0], LUG_D)
        bool_(lug, tb.createCylinderOrCone(P(x, y, LUG_Z[0]), LUG_D / 20, P(x, y, LUG_Z[1]), LUG_TIP_D / 20), UNION)
        bool_(lug, make_peg(x, y), UNION)
        bool_(body, lug, UNION)
    for k in range(AIR_N):
        a = AIR_A + k * 360.0 / AIR_N
        (x0, y0), (x1, y1) = polar(10, a), polar(32, a)
        bool_(body, tb.createCylinderOrCone(P(x0, y0, AIR_Z), AIR_D / 20, P(x1, y1, AIR_Z), AIR_D / 20), DIFF)
    for k in range(S_N):
        (x, y), (nx, ny) = panel_hole(k)
        i, o = S_T / 2 + 0.3, S_T / 2 + 1.0         # inside only 0.3 past the wall: the next panel is 0.5 away
        bool_(body, tb.createCylinderOrCone(P(x - i * nx, y - i * ny, AIR2_Z), AIR2_D / 20, P(x + o * nx, y + o * ny, AIR2_Z), AIR2_D / 20), DIFF)
    turn(body, S_PHI)                               # from here on: hub frame (screws, tube hole)
    for a in SCREW_A:
        x, y = polar(SCREW_R, a)
        bool_(body, cyl(x, y, S_ROOF - 0.5, S_TOP + 0.5, SCREW_HOLE), DIFF)
    bool_(body, cyl(H_TUBE_X, 0, S_ROOF - 0.5, S_TOP + 0.5, H_EXIT_D), DIFF)
    return body


def prism(pts, z0, z1):
    """Prism over a convex or concave polygon (any winding)."""
    a = sum(x0 * y1 - x1 * y0 for (x0, y0), (x1, y1) in zip(pts, pts[1:] + pts[:1]))
    q = pts if a > 0 else pts[::-1]
    return poly_solid([(max(z0, z1), q), (min(z0, z1), q)])


def make_clip(x=0.0, y=0.0, z_top=CLIP_H, bore=CLIP_ID, ribs=0, face=0.0):
    """C-clip: slot (bore - 0.6) open toward direction `face` (deg), slot corners R0.4, 0.3 chamfers on bore and rim."""
    zb, c, ro, ri = z_top - CLIP_H, CLIP_C, CLIP_OD / 2, bore / 2
    h, f = (bore - CLIP_SLOT) / 2, CLIP_R

    def fr(z0, z1, r0, r1):
        return tb.createCylinderOrCone(P(0, 0, z0), r0 / 10, P(0, 0, z1), r1 / 10)
    b = fr(zb + c, z_top - c, ro, ro)
    bool_(b, fr(zb, zb + c, ro - c, ro), UNION)
    bool_(b, fr(z_top - c, z_top, ro, ro - c), UNION)
    for i in range(ribs):                               # raised marks on the sides: nothing is cut out of the C
        nx, ny = polar(ro, (75, -75, 105, -105)[i])
        bool_(b, cyl(nx, ny, zb, z_top, 1.0), UNION)
    bool_(b, fr(zb - 0.1, z_top + 0.1, ri, ri), DIFF)
    bool_(b, fr(zb - 0.1, zb + c, ri + c + 0.1, ri), DIFF)
    bool_(b, fr(z_top - c, z_top + 0.1, ri, ri + c + 0.1), DIFF)
    z0, z1 = zb - 0.5, z_top + 0.5
    bool_(b, prism([(0, -h), (ro + 1, -h), (ro + 1, h), (0, h)], z0, z1), DIFF)
    yc = h + f
    x1, x2 = math.sqrt((ri + f) ** 2 - yc ** 2), math.sqrt((ro - f) ** 2 - yc ** 2)     # fillet centres: bore side, rim side
    for sg in (1, -1):
        t = prism([(x1, sg * yc), (x1 * (h - 0.1) / yc, sg * (h - 0.1)), (x1, sg * (h - 0.1))], z0, z1)
        bool_(t, cyl(x1, sg * yc, z0 - 1, z1 + 1, 2 * f), DIFF)
        bool_(b, t, DIFF)
        k = (ro + 1) / (ro - f)
        t = prism([(x2, sg * yc), (x2 * k, sg * yc * k), (ro + 1.5, sg * (h - 0.1)), (x2, sg * (h - 0.1))], z0, z1)
        bool_(t, cyl(x2, sg * yc, z0 - 1, z1 + 1, 2 * f), DIFF)
        bool_(b, t, DIFF)
    turn(b, face)
    m = adsk.core.Matrix3D.create()
    m.translation = V(x / 10, y / 10, 0)
    tb.transform(b, m)
    return b


def fitted_clips(r=LUG_R, phi=S_PHI, out=0.0, bore=CLIP_ID):
    """One clip per peg, slot toward the axis; out = distance still to be pushed in from outside."""
    return [make_clip(*polar(r + out, a), z_top=CLIP_Z, bore=bore, face=a + 180) for a in crest_angles(phi)]


def star_tube_path(dia):
    cx, cz = H_TUBE_X + H_BEND_R, H_TUBE_Z - H_BEND_R
    out = [cylx(cx, H_D / 2 + 1, 0, H_TUBE_Z, dia)]
    pts = [(cx - H_BEND_R * math.sin(math.pi / 2 * i / 14), cz + H_BEND_R * math.cos(math.pi / 2 * i / 14)) for i in range(15)]
    for (x0, z0), (x1, z1) in zip(pts, pts[1:]):
        out.append(tb.createCylinderOrCone(P(x0, 0, z0), dia / 20, P(x1, 0, z1), dia / 20))
        out.append(tb.createSphere(P(x1, 0, z1), dia / 20))
    out.append(cyl(H_TUBE_X, 0, H_STOP, cz, dia))
    return out


def star_snap():
    """FIX5: get_snap() needs FULL ASSEMBLE open. Otherwise take everything above z = 2 of the v5 inner part."""
    app = adsk.core.Application.get()
    if any(app.documents.item(i).name == SNAP_DOC for i in range(app.documents.count)):
        return get_snap()
    d = adsk.fusion.Design.cast(app.activeProduct)
    occ = [o for o in d.rootComponent.occurrences if o.component.name == COMP_V5][0]
    src = [b for b in occ.component.bRepBodies if b.name.startswith('Loi trong')][0]
    s = tb.copy(src)
    tb.transform(s, occ.transform2)
    bb = s.boundingBox
    m = adsk.core.Matrix3D.create()                       # inverse of _y_up(dx, dy, dz)
    m.setToRotation(math.pi / 2, V(1, 0, 0), P(0, 0, 0))
    c = adsk.core.Matrix3D.create()
    z_bb = zs()[2]
    c.translation = adsk.core.Vector3D.create(-(bb.minPoint.x + bb.maxPoint.x) / 2, z_bb / 10 - bb.minPoint.y,
                                              -(bb.minPoint.z + bb.maxPoint.z) / 2)
    tb.transform(s, c)
    tb.transform(s, m)
    bool_(s, cyl(0, 0, TOP_Z, 30, 80), INTER)
    return s


def make_star_hub():
    zg0, zg1, dg = H_GROOVE
    b = cyl(0, 0, zg0, TOP_Z, H_D)
    bool_(b, cyl(0, 0, zg1, zg0, dg), UNION)
    bool_(b, cone(H_FLANGE, zg1, H_D / 2, dg / 2), UNION)
    bool_(b, cyl(0, 0, S_TOP, H_FLANGE, H_D), UNION)
    bool_(b, star_snap(), UNION)
    for seg in star_tube_path(H_BORE):
        bool_(b, seg, DIFF)
    bool_(b, cylx(H_D / 2 - H_CBORE[1], H_D / 2 + 1, 0, H_TUBE_Z, H_CBORE[0]), DIFF)
    bool_(b, cyl(H_TUBE_X, 0, S_TOP - 1, H_STOP + 0.01, H_EXIT_D), DIFF)
    for a in SCREW_A:
        x, y = polar(SCREW_R, a)
        bool_(b, cyl(x, y, S_TOP - 1, S_TOP + INSERT_L, INSERT_D), DIFF)
    return b


def make_washer():
    z1, z0 = W_Z                                          # z0 = egg side
    e = W_EASE

    def fr(x, y, za, zb, ra, rb):
        return tb.createCylinderOrCone(P(x, y, za), ra / 10, P(x, y, zb), rb / 10)
    b = cyl(0, 0, z0 + e, z1, W_D)
    bool_(b, fr(0, 0, z0, z0 + e, W_D / 2 - e, W_D / 2), UNION)
    bool_(b, cyl(H_TUBE_X, 0, z0 - 1, z1 + 1, H_EXIT_D), DIFF)
    bool_(b, fr(H_TUBE_X, 0, z0 - 0.1, z0 + e, H_EXIT_D / 2 + e + 0.1, H_EXIT_D / 2), DIFF)
    for a in SCREW_A:
        x, y = polar(SCREW_R, a)
        bool_(b, cyl(x, y, z0 - 1, z1 + 1, SCREW_HOLE), DIFF)
        dc = (CSK_D - SCREW_HOLE) / 2
        bool_(b, fr(x, y, z0 - 0.1, z0 + dc, CSK_D / 2 + 0.1, SCREW_HOLE / 2), DIFF)
    for sg, (lo, hi) in ((1, (z0 - 1, z1 + 1)), (-1, (z1 - W_CH, z1 + 1))):       # FIX2
        c, s = math.cos(math.radians(W_SLOT_A)), sg * math.sin(math.radians(W_SLOT_A))
        bool_(b, obox(H_TUBE_X + 5 * c, 5 * s, (lo + hi) / 2, c, s, 10, W_SLOT, hi - lo), DIFF)
        if sg > 0:                                        # eased slot edges on the egg side
            def rect(w):
                return [(H_TUBE_X + u * c - v * s, u * s + v * c) for u, v in ((0, -w), (10, -w), (10, w), (0, w))]
            bool_(b, poly_solid([(z0 + e, rect(W_SLOT / 2)), (z0 - 0.1, rect(W_SLOT / 2 + e + 0.1))]), DIFF)
    return b


def make_screw(a):
    """M3x8 countersunk, reference only. The D6.0 head sits 0.2 below the face of the D6.4 countersink."""
    x, y = polar(SCREW_R, a)
    zh = W_Z[1] + (CSK_D - SCREW_HEAD) / 2
    b = cyl(x, y, zh, zh + 8, 3.0)
    bool_(b, tb.createCylinderOrCone(P(x, y, zh), SCREW_HEAD / 20, P(x, y, zh + 1.5), 0.15), UNION)
    return b


def make_star_tube():
    b = None
    for seg in star_tube_path(5.0):
        b = seg if b is None else bool_(b, seg, UNION)
    bool_(b, cylx(H_D / 2, H_D / 2 + 15, 0, H_TUBE_Z, 5.0), UNION)
    return b


def make_egg(shift=0.0, n=48):
    """Egg as a stack of cones whose corners lie just outside the ellipsoid. shift < 0 = less inserted."""
    zc, h = EGG_TIP - EGG_H / 2 + shift, EGG_H / 2
    k = 1 / math.cos(math.pi / n / 2)
    b = None
    for i in range(n):
        t0, t1 = math.pi * i / n, math.pi * (i + 1) / n
        r0, r1 = max(EGG_R * k * math.sin(t0), 0.02), max(EGG_R * k * math.sin(t1), 0.02)
        c = cone(zc - h * math.cos(t0), zc - h * math.cos(t1), r0, r1)
        b = c if b is None else bool_(b, c, UNION)
    return b


def make_belt():
    r = S_RC * S_OUT + 0.02

    def pr(rad, z0, z1):
        return poly_solid([(z, [polar(rad, a) for a in crest_angles()]) for z in (z0, z1)])
    b = pr(r + 0.1, *BELT_Z)
    bool_(b, pr(r, BELT_Z[0] + 1, BELT_Z[1] - 1), DIFF)
    return b


def make_coupon():
    c = make_cage()
    bool_(c, cyl(0, 0, -80, -57, 90), INTER)
    m = adsk.core.Matrix3D.create()                       # pegs up, cut face on z = 0
    m.setToRotation(math.pi, V(1, 0, 0), P(0, 0, 0))
    m.translation = V(0, 0, -5.7)
    tb.transform(c, m)
    return c


# ---------------- build ----------------
def star_doc():
    app = adsk.core.Application.get()
    if app.activeDocument.name.split(' v')[0] != 'test':
        raise Exception('active document is not test: ' + app.activeDocument.name)
    return adsk.fusion.Design.cast(app.activeProduct)


def build_star(dx=-300.0, dz=-40.0):
    d = star_doc()
    root = d.rootComponent
    dy = -(EGG_TIP - EGG_H) + 1.0                         # egg bottom 1 mm above the ground plane
    up = lambda b: _y_up(b, dx, dy, dz)
    items = [('Khung nep sao (in TPU 90A, mai xuong ban)', up(make_cage())),
             ('Than noi snap (in PETG, snap xuong ban)', up(make_star_hub())),
             ('Vong dem kep mai (in PETG)', up(make_washer()))]
    for i, c in enumerate(fitted_clips()):
        items.append(('Kep chu C %02d (in PETG)' % (i + 1), up(c)))
    for i, a in enumerate(SCREW_A):
        items.append(('Vit M3x8 dau chim %d (mua, khong in)' % (i + 1), up(make_screw(a))))
    items += [('Ong silicone 3x5 (mo phong, khong in)', up(make_star_tube())),
              ('Trung D49 (vat mau, khong in)', up(make_egg())),
              ('Dai phim (tuy chon, khong in)', up(make_belt()))]
    comp = _new_comp(root, COMP_S1).component
    _add(comp, d, items)
    for b in comp.bRepBodies:
        if b.name.startswith('Dai phim'):
            b.isLightBulbOn = False

    dx2 = dx - 95
    comp = _new_comp(root, COMP_S2).component
    _add(comp, d, [('Mieng thu mieng khung (in TPU 90A)', _y_up(make_coupon(), dx2, 0, dz))] +
         [('Kep thu lo %.1f - %d gan (in PETG)' % (q, i + 1), _y_up(make_clip(-15 + 10 * i, -45, bore=q, ribs=i + 1), dx2, 0, dz))
          for i, q in enumerate(CLIP_TEST)])

    dx3 = dx2 - 85
    n = S_N + CLIP_SPARE
    comp = _new_comp(root, COMP_S3).component
    _add(comp, d, [('Kep chu C %02d (in PETG)' % (i + 1), _y_up(make_clip(10 * (i % 5) - 20, 10 * (i // 5) - 15), dx3, 0, dz))
                   for i in range(n)])
    print('built star gripper')


# ---------------- checks ----------------
def s_in(b, x, y, z):
    return b.pointContainment(P(x, y, z)) == adsk.fusion.PointContainment.PointInsidePointContainment


def s_ov(a, b):
    t = tb.copy(a)
    bool_(t, tb.copy(b), INTER)
    return t.volume * 1000


def s_cross(b, p, v, s0, s1, step=0.05):
    """Distances along p + s v (v unit) at which the ray enters / leaves the body."""
    f = lambda s: s_in(b, p[0] + s * v[0], p[1] + s * v[1], p[2] + s * v[2])
    out, s, st = [], s0, f(s0)
    while s < s1:
        e = s + step
        n = f(e)
        if n != st:
            a, c = s, e
            for _ in range(14):
                m = (a + c) / 2
                if f(m) == st:
                    a = m
                else:
                    c = m
            out.append((round((a + c) / 2, 4), n))
            st = n
        s = e
    return out


def overhangs(body, up_z, bed_z, limit=45.0):
    """Faces (mesh facets) whose downward side is flatter than limit deg from horizontal, bed face excluded."""
    res = []
    for f in body.faces:
        mc = f.meshManager.createMeshCalculator()
        mc.surfaceTolerance = 0.002
        me = mc.calculate()
        co, ix = me.nodeCoordinatesAsDouble, me.nodeIndices
        nn = me.normalVectorsAsDouble
        area, worst, zz = 0.0, 90.0, []
        for t in range(0, len(ix), 3):
            q = [[co[3 * i + j] * 10 for j in range(3)] for i in ix[t:t + 3]]
            u = [q[1][j] - q[0][j] for j in range(3)]
            w = [q[2][j] - q[0][j] for j in range(3)]
            cr = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
            ln = math.sqrt(sum(c * c for c in cr))
            if ln < 1e-9:
                continue
            i0 = ix[t]
            if sum(cr[j] * nn[3 * i0 + j] for j in range(3)) < 0:
                cr = [-c for c in cr]
            down = -cr[2] / ln * up_z
            if down <= 0:
                continue
            if all(abs(p[2] - bed_z) < 0.01 for p in q):
                continue
            ang = math.degrees(math.acos(min(1.0, down)))        # 0 = flat ceiling, 90 = vertical wall
            worst = min(worst, ang)
            if ang < limit - 0.3:
                area += ln / 2
                zz += [p[2] for p in q]
        if area > 0.01:
            res.append((round(min(zz), 2), round(max(zz), 2), round(worst, 1), round(area, 2), f.geometry.classType().split('::')[-1]))
    return sorted(res)


def check_star(part='all'):
    want = lambda k: part in ('all', k)
    cage, hub, wash, tube, egg = make_cage(), make_star_hub(), make_washer(), make_star_tube(), make_egg()
    clips = fitted_clips()
    screws = [make_screw(a) for a in SCREW_A]
    if want('solid'):
        for n, b, r in (('cage', cage, RHO_TPU), ('hub', hub, RHO_PETG), ('washer', wash, RHO_PETG), ('clip', clips[0], RHO_PETG),
                        ('coupon', make_coupon(), RHO_TPU), ('test clip 4', make_clip(bore=3.6, ribs=4), RHO_PETG), ('tube', tube, 0), ('egg', egg, 0)):
            sm = [round(f.area * 100, 3) for f in b.faces if f.area * 100 < 0.3]
            se = [round(e.length * 10, 3) for e in b.edges if e.length * 10 < 0.1]
            print('%s: solid %s lumps %d faces %d vol %.3f cm3 mass %.2f g bbox %s | faces<0.3mm2 %d %s | edges<0.1mm %d %s' % (
                n, b.isSolid, b.lumps.count, b.faces.count, b.volume, b.volume * r, bbox_mm(b), len(sm), sm[:6], len(se), se[:6]))
        bad = [f for f in cage.faces if f.geometry.classType().endswith('NurbsSurface')]
        print('cage nurbs faces', len(bad), '| snap bbox', bbox_mm(star_snap()))
    if want('ov'):
        c_all = tb.copy(clips[0])
        for c in clips[1:]:
            bool_(c_all, tb.copy(c), UNION)
        sc = tb.copy(screws[0])
        for s in screws[1:]:
            bool_(sc, tb.copy(s), UNION)
        parts = [('cage', cage), ('hub', hub), ('washer', wash), ('clips', c_all), ('tube', tube), ('egg', egg), ('screws', sc)]
        for i in range(len(parts)):
            for j in range(i + 1, len(parts)):
                print('overlap %s x %s %.4f mm3' % (parts[i][0], parts[j][0], s_ov(parts[i][1], parts[j][1])))
        ins = []
        for k in range(0, 80, 5):
            e = make_egg(-k)
            ins.append((k, round(sum(s_ov(e, q) for q in (cage, wash, c_all, sc)), 3)))
        print('egg lowered by k mm: overlap with cage+washer+clips+screws', ins)
    if want('wall'):
        hubf_cage, cage = cage, turn(tb.copy(cage), -S_PHI)             # cage frame: crest 0 on +X
        t_half = S_HALF / 2
        for z in (-26, -30, -36, -40, -41, -42, -50, -60, -70, -74.5):
            on_sh = z > S_ZO - S_OUT * S_K
            vals = []
            for pnl in (0, 1, 5, 18):
                a0, a1 = pnl * S_HALF, (pnl + 1) * S_HALF
                r0, r1 = (S_RC, S_RR) if pnl % 2 == 0 else (S_RR, S_RC)
                s = ((S_ZO + S_ZI) / 2 - z) / S_K if on_sh else 1.0
                p0, p1 = (r0 * s * math.cos(a0), r0 * s * math.sin(a0)), (r1 * s * math.cos(a1), r1 * s * math.sin(a1))
                nx, ny = p1[1] - p0[1], p0[0] - p1[0]
                ln = math.hypot(nx, ny)
                nx, ny, nz = nx / ln, ny / ln, 0.0
                if on_sh:
                    q = math.hypot(S_D, S_K)
                    nx, ny, nz = nx * S_K / q, ny * S_K / q, S_D / q
                for u in (0.15, 0.3, 0.7, 0.85):
                    p = (p0[0] + u * (p1[0] - p0[0]), p0[1] + u * (p1[1] - p0[1]), z)
                    if not s_in(cage, *p):
                        continue                                   # an air hole
                    cr = s_cross(cage, p, (nx, ny, nz), -4, 4)
                    neg, pos = [c for c, _ in cr if c < 0], [c for c, _ in cr if c > 0]
                    if neg and pos:
                        vals.append(pos[0] - neg[-1])
            print('wall z %.1f: min %.3f max %.3f (n %d)' % (z, min(vals), max(vals), len(vals)))
        for z in (-24, -30, -42, -60, -74.9):
            cr0 = s_cross(cage, (0, 0, z), (1, 0, 0), 12, 40)
            crr = s_cross(cage, (0, 0, z), (math.cos(S_HALF), math.sin(S_HALF), 0), 12, 40)
            print('z %.1f radial cuts crest %s | root %s' % (z, cr0, crr))
        print('roof thickness', s_cross(cage, (0, 0, -30), (0, 0, 1), 0, 12))
        # gaps between neighbouring panels, measured tangentially half way down the grooves
        for name, z in (('top', -26.0), ('shoulder', -36.0), ('middle', -50.0), ('mouth', -66.0), ('lug', -73.0)):
            so = min((S_ZO - z) / S_K, S_OUT)
            si = min((S_ZI - z) / S_K, S_IN)
            res = []
            for sc_, a in ((so, S_HALF), (si, 0.0)):
                rm = (S_RR + S_RC) / 2 * sc_
                # tangential line at mid groove depth
                p, v = (rm * math.cos(a), rm * math.sin(a), z), (-math.sin(a), math.cos(a), 0)
                cr = s_cross(cage, p, v, -6, 6)
                neg, pos = [c for c, _ in cr if c < 0], [c for c, _ in cr if c > 0]
                res.append(round(pos[0] - neg[-1], 2) if neg and pos and not s_in(cage, *p) else 'solid')
            print('groove width at half depth, %s z %.0f: outer %s inner %s' % (name, z, res[0], res[1]))
        cage = hubf_cage
    if want('egg'):
        zc = EGG_TIP - EGG_H / 2
        print('equator z %.2f, egg bottom %.2f, egg r %.3f, root inner r %.3f, gap %.3f' % (
            zc, EGG_TIP - EGG_H, EGG_R, S_RR * S_IN, S_RR * S_IN - EGG_R))
        best = (99, 0)
        for i in range(0, 481):
            z = EGG_TIP - i * 0.1
            r = EGG_R * math.sqrt(max(0, 1 - ((z - zc) / (EGG_H / 2)) ** 2))
            ri = S_RR * min((S_ZI - z) / S_K, S_IN)
            best = min(best, (round(ri - r, 3), round(z, 1)))
        print('min radial egg gap over the whole cage (gap, z)', best, '| egg tip to washer face %.2f, to the plane of the screw heads %.2f' % (
            W_Z[1] - EGG_TIP, W_Z[1] + (CSK_D - SCREW_HEAD) / 2 - EGG_TIP))
        # lugs and clips reach inward to:
        print('lug inner r %.2f, clip inner r %.2f, clip outer r %.2f' % (LUG_R - LUG_D / 2, LUG_R - CLIP_OD / 2, LUG_R + CLIP_OD / 2))
    if want('clip'):
        ch = 2 * LUG_R * math.sin(S_HALF)
        rc = LUG_R - (S_RC - CLOSED_RC)
        chc = 2 * rc * math.sin(S_HALF)
        ds = PEG_SHANK + 2 * LATEX
        R, th = (CLIP_OD + CLIP_ID) / 4, (CLIP_OD - CLIP_ID) / 2
        for q in CLIP_TEST:
            R, th, sl = (CLIP_OD + q) / 4, (CLIP_OD - q) / 2, q - CLIP_SLOT
            print('bore %.1f slot %.1f: head larger than bore by %.2f bare, on shank+latex %.2f play %.2f, slot must open or squeeze %.2f, strain if the clip opens all of it %.1f%%' % (
                q, sl, PEG_HEAD - q, ds, q - ds, ds - sl, 100 * th * (ds - sl) / (3 * math.pi * R * R)))
        # real bodies: clip on its peg pulled straight down must hit the head
        k = make_clip(*polar(LUG_R, S_PHI), z_top=CLIP_Z, face=S_PHI + 180)
        res = []
        for dz_ in (0.2, 0.5, 1.0, 1.5):
            q = tb.copy(k)
            m = adsk.core.Matrix3D.create()
            m.translation = V(0, 0, -dz_ / 10)
            tb.transform(q, m)
            res.append((dz_, round(s_ov(q, cage), 2)))
        print('clip pulled down by dz: overlap with the peg head mm3', res)
        # side insertion from outside, one clip, neighbours fitted; shank with latex as a D3.2 cylinder
        a = S_PHI
        sleeve = cyl(*polar(LUG_R, a), PEG_Z[0], S_LIP, ds)
        nb = [make_clip(*polar(LUG_R, a + g_), z_top=CLIP_Z, face=a + g_ + 180) for g_ in (22.5, -22.5)]
        for nm, face, sg in (('slot to the axis, pushed from outside', a + 180, 1), ('slot outward, pushed from outside', a, 1), ('slot outward, pushed from inside', a, -1)):
            rows = []
            for o in (10, 6, 4, 3, 2.5, 2, 1.5, 1, 0.5, 0):
                q = make_clip(*polar(LUG_R + sg * o, a), z_top=CLIP_Z, face=face)
                rows.append((o, round(s_ov(q, cage), 2), round(s_ov(q, sleeve), 2), round(sum(s_ov(q, n) for n in nb), 2)))
            print(nm, ': (distance, overlap cage, shank+latex, neighbours)', rows)
        print('axial: shank %.2f - clip %.2f - latex %.2f = %.2f' % (S_LIP - PEG_Z[0], CLIP_H, LATEX, S_LIP - PEG_Z[0] - CLIP_H - LATEX))
        print('clip gap open %.2f, closed (peg r %.2f) %.2f' % (ch - CLIP_OD, rc, chc - CLIP_OD))
        L2 = math.sqrt(CLOSED_RR ** 2 + CLOSED_RC ** 2 - 2 * CLOSED_RR * CLOSED_RC * math.cos(S_HALF))
        d2 = CLOSED_RR * CLOSED_RC * math.sin(S_HALF) / L2
        so, si = 1 + S_T / 2 / d2, 1 - S_T / 2 / d2
        ring = poly_solid([(z, star_pts(so, CLOSED_RR, CLOSED_RC)) for z in (-71, -75)])
        bool_(ring, poly_solid([(z, star_pts(si, CLOSED_RR, CLOSED_RC)) for z in (-70, -76)]), DIFF)
        cc = fitted_clips(rc, 0)[:3]
        lugs = [bool_(cyl(*polar(rc, a), -75, -71, LUG_D), make_peg(*polar(rc, a)), UNION) for a in crest_angles(0)[:3]]
        print('closed: panel L %.3f (open %.3f), root inner r %.2f, egg r at lip %.2f | overlaps clip-clip %.3f clip-ring %.3f clip-egg %.3f lug-lug %.3f lug-egg %.3f ring-egg %.3f' % (
            L2, S_L, CLOSED_RR * si, EGG_R * math.sqrt(1 - ((S_LIP - EGG_TIP + EGG_H / 2) / (EGG_H / 2)) ** 2),
            s_ov(cc[0], cc[1]), s_ov(cc[0], ring), s_ov(cc[0], egg), s_ov(lugs[0], lugs[1]), s_ov(lugs[0], egg), s_ov(ring, egg)))
        # length of panel left free to bend beside the lug (centre line, open)
        ca = (S_RC - S_RR * math.cos(S_HALF)) / S_L           # cos of the panel direction against the radius at the crest
        off = S_RC - LUG_R
        t = off * ca + math.sqrt((LUG_D / 2) ** 2 - (off * math.sqrt(1 - ca * ca)) ** 2)
        print('panel length held by the lug %.2f of %.2f, free %.2f' % (t, S_L, S_L - t))
    if want('air'):
        solids = [cage, hub, wash] + screws + clips
        c, s = math.cos(math.radians(W_SLOT_A)), math.sin(math.radians(W_SLOT_A))

        def path_ok(pts):
            hit = []
            for a, b in zip(pts, pts[1:]):
                n = max(2, int(math.dist(a, b) / 0.2))
                for i in range(n + 1):
                    q = [a[j] + (b[j] - a[j]) * i / n for j in range(3)]
                    if any(s_in(o, *q) for o in solids):
                        hit.append([round(v, 2) for v in q])
            return hit[:3] or 'clear'
        x0, y0 = polar(22, AIR_A + S_PHI)
        x1, y1 = polar(31, AIR_A + S_PHI)
        bore = [(H_D / 2 + 1, 0, H_TUBE_Z), (H_TUBE_X + H_BEND_R, 0, H_TUBE_Z), (H_TUBE_X + H_BEND_R * (1 - math.sin(math.pi / 4)), 0, H_TUBE_Z - H_BEND_R * (1 - math.cos(math.pi / 4))),
                (H_TUBE_X, 0, H_TUBE_Z - H_BEND_R), (H_TUBE_X, 0, -23.5)]
        for nm, sg in (('through slot', 1), ('roof channel', -1)):
            r = 6.0
            e = (H_TUBE_X + r * c, sg * r * s)                     # just past the rim, inside an inner groove
            print('air path via', nm, path_ok(bore + [(e[0], e[1], -23.5), (e[0], e[1], -27.0), (x0 * 0.7, y0 * 0.7, AIR_Z), (x0, y0, AIR_Z), (x1, y1, AIR_Z), (*polar(32, 2 * S_PHI), -60)]))
        for k in range(AIR_N):
            a = AIR_A + S_PHI + k * 360.0 / AIR_N
            print('hole %d' % k, path_ok([(*polar(14, a), AIR_Z), (*polar(31, a), AIR_Z)]), end=' ')
        print()
        cf = turn(tb.copy(cage), -S_PHI)
        res, grooves, edge = [], set(), []
        for k in range(S_N):
            (x, y), (nx, ny) = panel_hole(k)
            c0 = polar(31.0, 22.5 * k)                                # inner groove, between lug-free walls
            pts = [(*c0, AIR2_Z), (x - 0.75 * nx, y - 0.75 * ny, AIR2_Z), (x + 2 * nx, y + 2 * ny, AIR2_Z), (*polar(33, 22.5 * k + 11.25), AIR2_Z)]
            bad = [q for a_, b_ in zip(pts, pts[1:]) for q in [[a_[j] + (b_[j] - a_[j]) * i / 40 for j in range(3)] for i in range(41)] if s_in(cf, *q)]
            res.append(not bad)
            grooves.add(k)
        (x, y), (nx, ny) = panel_hole(0)
        ux, uy = -ny, nx
        for u in (-1.35, 1.35):                                       # wall just beside the hole
            for sg in (1, -1):
                q = s_cross(cf, (x + sg * abs(u) * ux, y + sg * abs(u) * uy, AIR2_Z), (nx, ny, 0), -1.6, 1.6, 0.02)
                edge.append([v for v, _ in q])
        print('lower holes open from inner to outer groove: %d of 16, distinct outer grooves %d | centre r %.2f angle %.2f' % (sum(res), len(grooves), math.hypot(x, y), math.degrees(math.atan2(y, x))))
        print('wall 0.1 beside the hole', edge[:2], '| hole edge to inner fold line %.2f, to outer fold edge %.2f along the panel' % (
            AIR2_S - AIR2_D / 2 - S_T / 2 / math.tan(math.asin(S_D / S_RC)), AIR2_S - AIR2_D / 2 + S_T / 2 / math.tan(math.asin(S_D / S_RC))))
    if want('hub'):
        # smallest distance from the bore / counterbore / insert holes to the zip groove and to each other (dense sampling)
        zg0, zg1, dg = H_GROOVE
        cx, cz = H_TUBE_X + H_BEND_R, H_TUBE_Z - H_BEND_R
        cl = [(cx - H_BEND_R * math.sin(math.pi / 2 * i / 200), cz + H_BEND_R * math.cos(math.pi / 2 * i / 200)) for i in range(201)]
        cl += [(cx + i * 0.02, H_TUBE_Z) for i in range(21)] + [(H_TUBE_X, cz - i * 0.02) for i in range(int((cz - H_STOP) / 0.02))]
        g = 99
        for x, z in cl:
            dxg, dzg = max(0, dg / 2 - x), max(0, z - zg0, zg1 - z)
            g = min(g, math.hypot(dxg, dzg) - H_BORE / 2)
        print('bore -> zip groove %.2f | counterbore -> groove %.2f | insert -> groove root %.2f | insert -> bore %.2f | insert -> flange rim %.2f' % (
            g, H_TUBE_Z - H_CBORE[0] / 2 - zg0, dg / 2 - SCREW_R - INSERT_D / 2,
            math.dist(polar(SCREW_R, 60), (H_TUBE_X, 0)) - INSERT_D / 2 - H_BORE / 2, H_D / 2 - SCREW_R - INSERT_D / 2))
        print('probe solid between groove and counterbore (15, z -9.2..-7.9):', s_cross(hub, (15, 0, -12), (0, 0, 1), 0, 8))
        zh = W_Z[1] + (CSK_D - SCREW_HEAD) / 2
        print('screw: thread in the hub %.1f, tip z %.1f, hole end z %.1f, head face z %.2f, countersink rim r %.2f, land to the eased rim %.2f' % (
            zh + 8 - S_TOP, zh + 8, S_TOP + INSERT_L, zh, SCREW_R + CSK_D / 2, W_D / 2 - W_EASE - SCREW_R - CSK_D / 2))
        drv = tb.copy(cyl(*polar(SCREW_R, 60), -120, W_Z[1], 8.0))
        print('8 mm driver corridor through the mouth: cage %.3f mm3; washer passes the mouth: D%.0f < D%.1f' % (s_ov(drv, cage), W_D, 2 * S_RR * S_IN))
        led = [f for f in hub.faces if f.geometry.classType().endswith('Plane') and abs(f.boundingBox.minPoint.z * 10 - TOP_Z) < 1e-3 and abs(f.boundingBox.maxPoint.z * 10 - TOP_Z) < 1e-3]
        print('ledge at z 2: areas', [round(f.area * 100, 1) for f in led], 'height above the bed %.2f' % (bbox_mm(hub)[5] - TOP_Z))
    if want('tray'):
        sn = star_snap()
        print('snap turned: common volume / own volume', [(q, round(s_ov(sn, turn(tb.copy(sn), q)) / (sn.volume * 1000), 4)) for q in (22.5, 45, 90, 180)])
        # nearest triangle corner seen from the egg axis, tray frame (DE_BAI_GAP_VAT.md 3.3), triangle side 30.02
        cx, cy = 133.76 + 15.01 - 185.0, 20.67 - 30.02 * math.sqrt(3) / 6 - 25.0
        rc, be = math.hypot(cx, cy), math.degrees(math.atan2(cy, cx))
        print('corner at %.2f mm, bearing %.2f (mirrored tray %.2f)' % (rc, be % 360, -be % 360))
        for yaw in (0, 3, 5, 8.49, 11.25, 14):
            out = []
            for m in (1, -1):
                for sg in (1, -1):
                    q = m * be + sg * yaw
                    c = polar(rc, q)
                    clip_ = min(math.dist(c, polar(LUG_R, a)) for a in crest_angles()) - CLIP_OD / 2 - LATEX
                    off = min(abs((q - a + 180) % 360 - 180) for a in [k * 22.5 for k in range(16)])      # from a root direction
                    skin = rc * math.cos(math.radians(off)) - S_RC * S_OUT * math.cos(S_HALF) - LATEX
                    out.append((round(clip_, 2), round(skin, 2)))
            print('yaw error %.2f: (clip, taut skin) clearance for corner +/- and error +/-' % yaw, out)
        cp = make_coupon()
        for rad in (31.5, 32.5):
            for sh in (0, 3.0):
                pts = [(sh + rad * math.cos(t * math.pi / 720), rad * math.sin(t * math.pi / 720), 0.05) for t in range(1440)]
                on = [s_in(cp, *q) for q in pts]
                n = sum(1 for i in range(1440) if on[i] and not on[i - 1])
                print('bottle rim r %.1f shifted %.0f: rests on %d wall crossings, %.0f%% of the rim, longest free span %.1f mm' % (
                    rad, sh, n, 100 * sum(on) / 1440, max(len(z) for z in ''.join('1' if o else '0' for o in on * 2).split('1')) * math.pi * rad / 720))
        zc = EGG_TIP - EGG_H / 2
        print('egg above the cut face %.1f, egg r at the cut face %.2f' % (EGG_TIP + 57, EGG_R * math.sqrt(1 - ((-57 - zc) / (EGG_H / 2)) ** 2)))
    if want('ovh'):
        for n, b, u, bed in (('cage', cage, -1, S_TOP), ('coupon', make_coupon(), 1, 0.0), ('hub', hub, -1, bbox_mm(hub)[5]),
                             ('washer', wash, 1, W_Z[1]), ('clip', make_clip(), 1, 0.0), ('test clip 4', make_clip(bore=3.6, ribs=4), 1, 0.0)):
            r = overhangs(b, u, bed)
            grp = {}
            for q in r:
                grp.setdefault(q[:3] + (q[4],), []).append(q[3])
            print('overhangs flatter than 45 deg,', n, ':', [(k, len(v), 'area each', max(v)) for k, v in grp.items()][:14] or 'none')


# ---------------- STL export ----------------
STL_DIR = 'D:/Robot arm/in star gripper'


def lay(b, flip=False):
    """Turn a part into its print position: flip = snap / roof side down; lowest point on z = 0, centred in XY."""
    m = adsk.core.Matrix3D.create()
    if flip:
        m.setToRotation(math.pi, V(1, 0, 0), P(0, 0, 0))
        tb.transform(b, m)
    bb = bbox_mm(b)
    m = adsk.core.Matrix3D.create()
    m.translation = V(-(bb[0] + bb[1]) / 20, -(bb[2] + bb[3]) / 20, -b.boundingBox.minPoint.z)
    tb.transform(b, m)
    return b


def write_stl(path, bodies, tol=0.005):
    """Binary STL in mm, chord tolerance tol mm."""
    import struct
    tri = []
    for b in bodies:
        mc = b.meshManager.createMeshCalculator()
        mc.surfaceTolerance = tol / 10
        me = mc.calculate()
        co, ix, nn = me.nodeCoordinatesAsDouble, me.nodeIndices, me.normalVectorsAsDouble
        for t in range(0, len(ix), 3):
            q = [tuple(co[3 * i + j] * 10 for j in range(3)) for i in ix[t:t + 3]]
            u, w = [q[1][j] - q[0][j] for j in range(3)], [q[2][j] - q[0][j] for j in range(3)]
            n = [u[1] * w[2] - u[2] * w[1], u[2] * w[0] - u[0] * w[2], u[0] * w[1] - u[1] * w[0]]
            ln = math.sqrt(sum(c * c for c in n)) or 1.0
            tri.append(struct.pack('<12fH', *[c / ln for c in n], *q[0], *q[1], *q[2], 0))
    with open(path, 'wb') as f:
        f.write(b'star gripper (binary STL, mm)'.ljust(80, b' ') + struct.pack('<I', len(tri)) + b''.join(tri))


def print_parts():
    """file -> list of bodies, each already in print position."""
    return {
        '1_in truoc - mieng thu/mieng thu (TPU 90A).stl': [lay(make_coupon())],
        '1_in truoc - mieng thu/4 kep thu 3.0 3.2 3.4 3.6 (PETG).stl': [make_clip(10 * i - 15, 0, bore=q, ribs=i + 1) for i, q in enumerate(CLIP_TEST)],
        '2_cho ket qua thu/khung nep sao (TPU 90A).stl': [lay(make_cage(), True)],
        '2_cho ket qua thu/than noi snap (PETG, can support).stl': [lay(make_star_hub(), True)],
        '2_cho ket qua thu/vong dem kep mai (PETG).stl': [lay(make_washer())],
        '2_cho ket qua thu/bo 20 kep chu C (PETG).stl': [make_clip(10 * (i % 5) - 20, 10 * (i // 5) - 15) for i in range(S_N + CLIP_SPARE)],
    }


def export_star():
    import os
    for name, bodies in print_parts().items():
        path = STL_DIR + '/' + name
        os.makedirs(os.path.dirname(path), exist_ok=True)
        write_stl(path, bodies)


def verify_star():
    """Read the STL files back: size, bed contact, closed and consistently oriented mesh, number of shells, volume."""
    import os, struct
    for name, bodies in print_parts().items():
        path = STL_DIR + '/' + name
        d = open(path, 'rb').read()
        n = struct.unpack_from('<I', d, 80)[0]
        ids, tris, vol, bed = {}, [], 0.0, 0.0
        for t in range(n):
            v = struct.unpack_from('<12f', d, 84 + 50 * t)
            q = [v[3:6], v[6:9], v[9:12]]
            tris.append([ids.setdefault(tuple(round(c, 4) for c in w), len(ids)) for w in q])
            a, b, c = q
            vol += (a[0] * (b[1] * c[2] - b[2] * c[1]) - a[1] * (b[0] * c[2] - b[2] * c[0]) + a[2] * (b[0] * c[1] - b[1] * c[0])) / 6
            if all(abs(w[2]) < 1e-3 for w in q):
                bed += abs((b[0] - a[0]) * (c[1] - a[1]) - (c[0] - a[0]) * (b[1] - a[1])) / 2
        edges, degen = {}, 0
        for t in tris:
            if len(set(t)) < 3:
                degen += 1
                continue
            for a, b in zip(t, t[1:] + t[:1]):
                edges[(a, b)] = edges.get((a, b), 0) + 1
        bad = sum(1 for (a, b), k in edges.items() if k != 1 or edges.get((b, a), 0) != 1)
        par = list(range(len(ids)))

        def root_(i):
            while par[i] != i:
                par[i] = par[par[i]]
                i = par[i]
            return i
        for a, b in edges:
            par[root_(a)] = root_(b)
        shells = len({root_(a) for a, _ in edges})
        lo = [min(k[j] for k in ids) for j in range(3)]
        hi = [max(k[j] for k in ids) for j in range(3)]
        ref = sum(b.volume for b in bodies) * 1000
        print('%s | %.0f KB, %d triangles, size ok %s | %s mm, z min %.4f, bed area %.0f mm2 | open/bad edges %d, degenerate %d, shells %d of %d | volume %.1f vs model %.1f mm3' % (
            name, len(d) / 1024, n, len(d) == 84 + 50 * n, ' x '.join('%.2f' % (h - l) for l, h in zip(lo, hi)), lo[2], bed, bad, degen, shells, len(bodies), vol, ref))
