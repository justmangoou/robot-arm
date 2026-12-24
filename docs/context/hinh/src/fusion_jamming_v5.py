# Granular-jamming gripper v5 (21/12, owner): TWO printed parts, snap-on-snap.
#   INNER "loi": v4 hub (tube bend, fill hole, filter basket, its own Multiboard snap) made SHORTER and WIDER:
#       cone 25 -> 10 mm, band 10 -> 8 mm (17 mm shorter), cone bottom D45 -> D50. The balloon covers the whole
#       inner part (zip at the neck + zip at the band), a filter cloth closes the cone bottom.
#   OUTER "vo": a bell that stops the coffee bag from bulging sideways so it wraps the object.
#       Top = a copy of the real "Adapter multiboard J5" (flange + octagonal connector ring) so the inner snap
#       clicks into it exactly as it clicks onto the robot, plus its OWN snap on top for the robot.
#       Cavity = inner surface + 7 mm radial (room for the zip-tie heads), wall 2.4, total height 59.5 incl. snap.
#       Oval window 16 x 24 (vertical) at the tube entry: balloon neck + tube go out there.
#   Assembly: tube through the window first, push the inner up from below until its snap clicks.
# Frame = inner frame of fusion_jamming.py: inner snap mating face z = 0, +Z up to the robot, tube exits +X.
import math
import adsk.core, adsk.fusion

exec(open('D:/Robot arm/robot-arm/docs/context/hinh/src/fusion_jamming.py', encoding='utf-8').read(), globals())

# ---- inner overrides (v4 functions read these globals when called) ----
# v5b (21/12, owner): both parts 2.5 mm smaller in diameter; no filter basket, no coffee fill hole / plug
# (the cone bottom is closed with loose paper/cloth); a second bead at the top of the band so the zip tie sits
# in a 7.5 mm groove between two beads and cannot slide up or down.
CONE_H, CONE_D = 10.0, 47.5
ZIP_GROOVE = 7.5
BAND_H = 2 * (2 * BEAD_R) + ZIP_GROOVE     # bead + 7.5 groove + bead = 12.3


def make_hub():
    z_ct, z_cb, z_bb, z_roof = zs()
    R0, R1 = NECK_D / 2, CONE_D / 2
    body = cyl(0, 0, z_ct, TOP_Z, NECK_D)
    bool_(body, cone(z_cb, z_ct + 0.01, R1, R0), UNION)
    bool_(body, cyl(0, 0, z_bb, z_cb, CONE_D), UNION)
    bool_(body, torus(R1, z_bb + BEAD_R, BEAD_R), UNION)              # lower bead
    bool_(body, torus(R1, z_cb - BEAD_R, BEAD_R), UNION)              # upper bead (top of the band)
    bool_(body, cyl(0, 0, z_bb - 3, z_bb, CONE_D + 6), DIFF)
    slope = (R1 - R0) / CONE_H
    w = WALL * math.sqrt(1 + slope ** 2)
    ri_roof = R0 + slope * (z_ct - z_roof) - w
    bool_(body, cone(z_cb, z_roof, R1 - w, ri_roof), DIFF)
    bool_(body, cyl(0, 0, z_bb - 1, z_cb, 2 * (R1 - w)), DIFF)
    bool_(body, get_snap(), UNION)
    for seg in tube_path(TUBE_HOLE):
        bool_(body, seg, DIFF)
    bool_(body, cylx(R0 - CBORE[1], R0 + 1, 0, TUBE_Z, CBORE[0]), DIFF)
    return body

# ---- outer ----
ADAPTER_COMP = 'Adapter multiboard J5'
FLANGE_T = 5.0         # adapter flange thickness: flange = zb-5 .. zb, connector ring below it (z 2 .. zb-5)
GAP = 7.0              # radial room between the inner surface and the outer cavity (zip-tie heads)
OWALL = 2.4            # outer wall (radial)
CAV_TOP = TOP_Z + 0.3  # cavity ceiling 0.3 above the inner neck top
OUTER_TOTAL = 68.5     # outer snap tip -> bell rim (59.5 + 4 for the zip groove + 5 more at the rim, owner 21/12)
FLARE = 1.0            # cavity radius grows by this from the cone bottom to the rim (bell look, easier insertion)
WIN = (16.0, 24.0)     # tube / balloon-neck window: width, height (vertical)

COMP_V5 = 'Jamming v5 - 2 lop'


def get_adapter():
    """Copy of every body of 'Adapter multiboard J5' in FULL ASSEMBLE, mapped like get_snap() (snap frame)."""
    app = adsk.core.Application.get()
    doc = [app.documents.item(i) for i in range(app.documents.count) if app.documents.item(i).name == SNAP_DOC][0]
    fd = adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
    m = adsk.core.Matrix3D.create()
    vals = [[0, 1, 0, -SNAP_CY / 10], [0, 0, -1, SNAP_CZ / 10], [-1, 0, 0, SNAP_FACE_X / 10], [0, 0, 0, 1]]
    for r in range(4):
        for c in range(4):
            m.setCell(r, c, vals[r][c])
    out = None
    for occ in fd.rootComponent.allOccurrences:
        if ADAPTER_COMP not in occ.fullPathName:
            continue
        for b in occ.component.bRepBodies:
            if not b.isSolid:
                continue
            s = tb.copy(b)
            tb.transform(s, occ.transform2)
            tb.transform(s, m)
            if out is None:
                out = s
            else:
                bool_(out, s, UNION)
    if out is None:
        raise Exception('adapter not found: ' + ADAPTER_COMP)
    return out


def bbox_mm(b):
    bb = b.boundingBox
    return [round(v * 10, 2) for v in (bb.minPoint.x, bb.maxPoint.x, bb.minPoint.y, bb.maxPoint.y, bb.minPoint.z, bb.maxPoint.z)]


def outer_geom():
    z_ct, z_cb, z_bb, z_roof = zs()
    ad = get_adapter()
    x0, x1, y0, y1, zf, zb = bbox_mm(ad)          # zf = adapter front (snap side), zb = flange back
    ring_r = max(x1, -x0, y1, -y0)
    snap_len = 7.95
    z_bot = zb + snap_len - OUTER_TOTAL
    return dict(z_ct=z_ct, z_cb=z_cb, z_bb=z_bb, ad=ad, ring_r=ring_r, zf=zf, zb=zb, z_bot=z_bot)


def cavity(g, extra=0.0):
    """Cavity (extra = 0) or outer skin (extra = OWALL) as one solid, z from below the rim to the ceiling."""
    rn = NECK_D / 2 + GAP + extra
    rc = CONE_D / 2 + GAP + extra
    rb = rc + FLARE
    s = cyl(0, 0, g['z_ct'], CAV_TOP, 2 * rn)
    bool_(s, cone(g['z_cb'], g['z_ct'] + 0.01, rc, rn), UNION)
    bool_(s, cone(g['z_bot'] - (1 if extra == 0 else 0), g['z_cb'] + 0.01, rb, rc), UNION)
    return s


def make_outer():
    g = outer_geom()
    rn_o = NECK_D / 2 + GAP + OWALL
    body = cavity(g, OWALL)
    # roof: 45 deg chamfer from the neck skin up to the adapter flange (prints snap-down without support)
    rf = 15.0
    bool_(body, cone(CAV_TOP - 0.01, CAV_TOP + (rn_o - rf), rn_o, rf), UNION)
    bool_(body, cyl(0, 0, CAV_TOP - 1, g['zb'], 2 * rf), UNION)
    bool_(body, cavity(g, 0.0), DIFF)
    # socket clearance for the inner snap, then the real adapter (flange + connector ring) and the top neck
    bool_(body, cyl(0, 0, CAV_TOP - 2, g['zb'] - FLANGE_T + 0.01, 2 * g['ring_r'] + 0.02), DIFF)
    bool_(body, tb.copy(g['ad']), UNION)
    bool_(body, cyl(0, 0, g['zb'] - 1.0, g['zb'] + TOP_Z, 2 * rf), UNION)
    snap = get_snap()
    mt = adsk.core.Matrix3D.create()
    mt.translation = adsk.core.Vector3D.create(0, 0, g['zb'] / 10)
    tb.transform(snap, mt)
    bool_(body, snap, UNION)
    # tube window: vertical stadium on +X at the tube height
    w, h = WIN
    zc = TUBE_Z
    win = cylx(NECK_D / 2 + 2, rn_o + 10, 0, zc + (h - w) / 2, w)
    bool_(win, cylx(NECK_D / 2 + 2, rn_o + 10, 0, zc - (h - w) / 2, w), UNION)
    bool_(win, obox((NECK_D / 2 + 2 + rn_o + 10) / 2, 0, zc, 1, 0, rn_o + 8 - NECK_D / 2, w, h - w), UNION)
    bool_(body, win, DIFF)
    # cut flat at the rim
    bool_(body, cyl(0, 0, g['z_bot'] - 10, g['z_bot'], 2 * (rn_o + 30)), DIFF)
    return body, g


def build_v5(dx=-200.0, dz=-40.0):
    d = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    for i in range(d.rootComponent.occurrences.count - 1, -1, -1):
        if d.rootComponent.occurrences.item(i).component.name == COMP_V5:
            d.rootComponent.occurrences.item(i).deleteMe()
    outer, g = make_outer()
    occ = _new_comp(d.rootComponent, COMP_V5)
    dy = -g['z_bot'] + 1.0
    _add(occ.component, d, [('Loi trong jamming v5 (in PETG)', _y_up(make_hub(), dx, dy, dz)),
                            ('Vo ngoai jamming v5 (in PETG, up snap xuong ban)', _y_up(outer, dx, dy, dz)),
                            ('Ong silicone 3x5 (mo phong, khong in)', _y_up(tube_model(), dx, dy, dz))])
    print('built jamming v5')


def check_v5():
    outer, g = make_outer()
    hub, tube = make_hub(), tube_model()
    snap_in = get_snap()

    def inside(b, x, y, z):
        return b.pointContainment(P(x, y, z)) == adsk.fusion.PointContainment.PointInsidePointContainment

    def overlap(a, b):
        t = tb.copy(a)
        bool_(t, tb.copy(b), adsk.fusion.BooleanTypes.IntersectionBooleanType)
        return t.volume * 1000

    print('adapter bbox (snap frame) mm', bbox_mm(g['ad']), 'ring r %.2f' % g['ring_r'])
    print('inner: %.1f cm3 %.0f g | outer: %.1f cm3 %.0f g | lumps inner %d outer %d' % (
        hub.volume, hub.volume * 1.27, outer.volume, outer.volume * 1.27, hub.lumps.count, outer.lumps.count))
    print('outer bbox', bbox_mm(outer), '-> total height %.1f, OD %.1f' % (
        bbox_mm(outer)[5] - bbox_mm(outer)[4], bbox_mm(outer)[1] - bbox_mm(outer)[0]))
    print('inner bbox', bbox_mm(hub), '-> total height %.1f' % (bbox_mm(hub)[5] - bbox_mm(hub)[4]))
    print('z: inner cone top %.1f, cone bottom %.1f, band bottom %.1f, outer rim %.1f (skirt below inner %.1f)' % (
        g['z_ct'], g['z_cb'], g['z_bb'], g['z_bot'], g['z_bb'] - g['z_bot']))
    # interference: inner snap vs adapter ring is the designed press fit; everything else must be 0
    print('overlap inner x outer %.2f mm3 (inner snap alone x outer %.2f: press fit of the latch)' % (
        overlap(hub, outer), overlap(snap_in, outer)))
    print('overlap tube x outer %.2f mm3' % overlap(tube, outer))
    # radial gaps (cavity wall vs inner surface) at the neck zip, band zip
    neck_rs = (NECK_D / 2 + 0.1, NECK_D / 2 + GAP - 0.1)
    band_rs = (CONE_D / 2 + 0.1, CONE_D / 2 + GAP - 0.1)
    print('gap neck r%.1f..%.1f empty %s | band r%.1f..%.1f empty %s' % (
        neck_rs[0], neck_rs[1], all(not inside(outer, 0.0, r, -8) for r in neck_rs),
        band_rs[0], band_rs[1], all(not inside(outer, 0.0, r, g['z_bb'] + 3) for r in band_rs)))
    print('wall solid: neck r%.1f %s, band r%.1f %s | window open x%.1f z%.1f %s / z%.1f %s' % (
        NECK_D / 2 + GAP + 1.2, inside(outer, 0.0, NECK_D / 2 + GAP + 1.2, -8),
        CONE_D / 2 + GAP + 1.2, inside(outer, 0.0, CONE_D / 2 + GAP + 1.2, g['z_bb'] + 3),
        NECK_D / 2 + GAP + 1.2, TUBE_Z, not inside(outer, NECK_D / 2 + GAP + 1.2, 0, TUBE_Z),
        TUBE_Z + 10, not inside(outer, NECK_D / 2 + GAP + 1.2, 0, TUBE_Z + 10)))
    # insertion from below: inner moved down 0..60 mm must never hit the outer (except the final snap)
    hits = []
    for dz in range(3, 61, 3):
        h = tb.copy(hub)
        mt = adsk.core.Matrix3D.create()
        mt.translation = adsk.core.Vector3D.create(0, 0, -dz / 10)
        tb.transform(h, mt)
        v = overlap(h, outer)
        if v > 0.01:
            hits.append((dz, round(v, 2)))
    print('insertion from below (inner lowered by dz mm) hits:', hits or 'none')
    small = [round(f.area * 100, 3) for f in outer.faces if f.area * 100 < 0.3]
    print('outer faces < 0.3 mm2:', len(small), small[:8])
