# Fusion script (run inside Fusion via MCP, document "FULL ASSEMBLE"): mimic (master) arm v2, half size.
# Replaces the placeholder "Tay mimic (nua co)". Does not touch any other occurrence (big arm, hop...).
#
# Local frame (mm): origin = base centre on the table, +Y up, +X = direction the tip points, +Z = right.
# All five pots sit on the LEFT (-Z) inside round shrouds, lugs pointing back/down -> one spiral wrap.
# Rest pose like the big arm: L1, L2 vertical, wrist horizontal (+X).
#   J1 axis Y | J2 (0,50) | J3 (0,107.5) | J4 (0,167.5) | J5 axis X at J4 height.
#
# Pot mounting learned from v2cd-all-parts (same WH148 pot):
#   * parent plate 3 mm: bushing hole D7.5 + slot 3.0 x (r 6.9..8.9) for the anti-rotation tab;
#   * child hub: counterbore D12.5 for the M7 nut, journal D7.5 over the bushing tip (the bushing carries the
#     joint, not the thin shaft), then bore D6.25 with a 0.5 mm rib across it that drops into the split slot of
#     the knurled shaft (rotation is driven by the rib, no press fit). Shaft kept at full 20 mm.
#   * second support on the right: hub stub D10 turning in the printed cap (bore D10.3), 0.5 mm rubber/PTFE washer
#     between hub and cap; the 2 cap screws squeeze the washer = adjustable joint friction.
# Assumption to verify on the real pot: with the shaft at MID travel the slot is parallel to the row of 3 lugs,
# and the tab sits opposite the lugs. The rib is drawn that way in the rest pose.
import adsk.core, adsk.fusion, math

NAME = 'Tay mimic v2 (nua co)'
OLD = ('Tay mimic (nua co):1', NAME + ':1')
ORIGIN_MM = (0.0, -10.0, 250.0)          # table at world y = -10
J2, J3, J4 = 50.0, 107.5, 167.5
SHAFT = 20.0
# z stack of a pitch joint (pot on -Z): shroud -20..-12, plate -12..-9, nut -9..-7, hub -8.5..8.5,
# stub 8.5..11.5, washer 8.5..9, cap 9..12
PLATE0, PLATE1, HUB0, HUB1, CAP0, CAP1, SHR0 = -12.0, -9.0, -8.5, 8.5, 9.0, 12.0, -20.0

tb = adsk.fusion.TemporaryBRepManager.get()
DIFF = adsk.fusion.BooleanTypes.DifferenceBooleanType
UNION = adsk.fusion.BooleanTypes.UnionBooleanType


def P(x, y, z):
    return adsk.core.Point3D.create(x / 10, y / 10, z / 10)


def V(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    ob = adsk.core.OrientedBoundingBox3D.create(P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), V(1, 0, 0), V(0, 1, 0),
                                                (x1 - x0) / 10, (y1 - y0) / 10, (z1 - z0) / 10)
    return tb.createBox(ob)


def obox(c, ldir, wdir, l, w, h):
    return tb.createBox(adsk.core.OrientedBoundingBox3D.create(P(*c), V(*ldir), V(*wdir), l / 10, w / 10, h / 10))


def cyl(p0, p1, r):
    return tb.createCylinderOrCone(P(*p0), r / 10, P(*p1), r / 10)


def cz(x, y, z0, z1, r):
    return cyl((x, y, z0), (x, y, z1), r)


def cy(x, z, y0, y1, r):
    return cyl((x, y0, z), (x, y1, z), r)


def cx(y, z, x0, x1, r):
    return cyl((x0, y, z), (x1, y, z), r)


def u(a, *bs):
    for b in bs:
        tb.booleanOperation(a, b, UNION)
    return a


def d(a, *bs):
    for b in bs:
        tb.booleanOperation(a, b, DIFF)
    return a


def add(p, q, k=1.0):
    return tuple(p[i] + k * q[i] for i in range(3))


def cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def pot(tag, face, a, t):
    """WH148 B10K. face = body face centre (bushing side), a = axis body->bushing, t = lug direction.
    Returns (fixed bodies, shaft body)."""
    w = cross(a, t)
    body = cyl(add(face, a, -7), face, 8.5)
    tab = obox(add(add(face, t, -7.9), a, 0.75), t, w, 1.2, 2.4, 1.5)
    bush = d(cyl(face, add(face, a, 7), 3.5), cyl(add(face, a, -0.1), add(face, a, 7.1), 3.0))
    nut = d(cyl(add(face, a, 3), add(face, a, 5), 5.75), cyl(add(face, a, 2.9), add(face, a, 5.1), 3.5))
    back = add(face, a, -6.5)
    parts = [('Chiet ap ' + tag + ' WH148 B10K', body), ('Vau chong xoay ' + tag, tab), ('Ren M7 ' + tag, bush),
             ('Dai oc M7 ' + tag, nut), ('Tam chan ' + tag, obox(add(back, t, 10), t, w, 6, 12, 1))]
    for k, n in ((-1, '3V3'), (0, tag), (1, 'GND')):
        parts.append(('Chan %s (%s)' % (tag, n), obox(add(add(back, t, 15), w, 5 * k), t, w, 4, 1.2, 0.6)))
    shaft = d(cyl(face, add(face, a, SHAFT), 3.0),
              obox(add(face, a, SHAFT - 4), a, t, 8.2, 1.0, 6.6))          # split slot, 1 mm x 8 mm, along w
    return parts, ('Truc ' + tag + ' (20, ranh xe)', shaft)


def hub_cuts(c, a, t, depth_from):
    """Holes of a child hub whose pot face is at c (centre of the pot body face), axis a, lug dir t.
    Plate is face..face+3; hub starts at face+3.5. Returns (cuts, rib to add back)."""
    cuts = [cyl(add(c, a, 3.4), add(c, a, 6), 6.25),          # nut counterbore
            cyl(add(c, a, 5.9), add(c, a, 7.5), 3.75),        # journal over the bushing tip (bushing ends at +7)
            cyl(add(c, a, 7.4), add(c, a, depth_from), 3.125)]  # keyed bore
    rib = obox(add(c, a, (SHAFT - 7 + depth_from) / 2), a, t, depth_from - (SHAFT - 7), 0.5, 6.4)
    return cuts, rib


def plate_cuts(c, a, t):
    """Bushing hole + tab slot in a 3 mm plate whose outer face (pot body face) is at c."""
    w = cross(a, t)
    return [cyl(add(c, a, -0.1), add(c, a, 3.1), 3.75),
            obox(add(add(c, t, -7.9), a, 1.5), t, w, 2.0, 3.0, 3.4)]


def shroud(x, y, t):
    """Round cover around a pot on the -Z side of a pitch joint, open toward the lugs (t)."""
    s = d(cz(x, y, SHR0, PLATE0, 12), cz(x, y, SHR0 - 0.1, PLATE0, 9.0))
    w = cross((0, 0, 1), t)
    d(s, obox((x + t[0] * 10, y + t[1] * 10, (SHR0 + PLATE0) / 2), t, w, 9, 13, 8.2))
    return s


def pitch_link(name, j0, j1, t1, rib_t0, screws, S=13.0):
    """Child of the joint at j0 (hub), parent of the joint at j1 (plate + shroud + cap). t1 = lug dir of pot j1,
    rib_t0 = lug dir of pot j0 (rib orientation)."""
    L = u(cz(0, j0, HUB0, HUB1, 10), cz(0, j0, HUB1, CAP1 - 0.5, 5),
          box(-7, 7, j0, j0 + 13, HUB0, HUB1),
          box(-8, 8, j0 + 13, j1 - S, PLATE0, HUB1),
          box(-12, 12, j1 - S, j1, PLATE0, PLATE1), cz(0, j1, PLATE0, PLATE1, 12),
          shroud(0, j1, t1))
    cuts, rib = hub_cuts((0, j0, PLATE0), (0, 0, 1), rib_t0, HUB1 + 0.1 - PLATE0)
    d(L, *cuts)
    u(L, rib)
    d(L, *plate_cuts((0, j1, PLATE0), (0, 0, 1), t1))
    d(L, *[cz(0, y, HUB1 - 5, HUB1 + 0.1, 2.2) for y in screws])          # M3 heat-set inserts for the cap
    cap = u(box(-8, 8, screws[0] - 4, j1, CAP0, CAP1), box(-12, 12, j1 - S, j1, CAP0, CAP1), cz(0, j1, CAP0, CAP1, 12))
    d(cap, cz(0, j1, CAP0 - 0.1, CAP1 + 0.1, 5.15), *[cz(0, y, CAP0 - 0.1, CAP1 + 0.1, 1.7) for y in screws])
    return [(name, L), ('Nap do ' + name + ' (in rieng, 2 x M3)', cap)]


def model():
    parts = {}
    BACK, DOWN, LEFT = (-1, 0, 0), (0, -1, 0), (0, 0, -1)
    # ---- M0 base ---------------------------------------------------------------------------------------------
    base = d(cy(0, 0, 0, 20, 48), cy(0, 0, 0, 17, 42))
    u(base, cy(0, 0, 0, 17, 15), d(cy(0, 0, 20, 20.5, 27), cy(0, 0, 19.9, 20.6, 22)))
    rdir, tdir = (math.sqrt(.5), 0, -math.sqrt(.5)), (math.sqrt(.5), 0, math.sqrt(.5))
    swc = (36 * rdir[0], 0, 36 * rdir[2])
    d(base, cy(0, 0, -0.1, 17, 9.25), box(-16, -6, -0.1, 17, -6.5, 6.5),
          *plate_cuts((0, 17, 0), (0, 1, 0), BACK),
          obox((swc[0], 18.5, swc[2]), rdir, tdir, 12.6, 18.8, 4),     # KCD1 rocker 19 x 13 cut-out
          cy(-32, -18.6, 16, 21, 5),                                   # spiral wrap entry
          box(-48.5, -41.5, 4, 11, -12, 12),                           # JST-XH 8P window
          box(41, 47, 19.4, 20.1, -0.6, 0.6))                          # J1 zero mark (+X)
    pj1, sj1 = pot('J1', (0, 17, 0), (0, 1, 0), BACK)
    parts['M0 De'] = [('De (rong day, nhet tai trong)', base),
                      ('Cong tac KCD1 ON-ON (uom)', u(obox((swc[0], 12.5, swc[2]), rdir, tdir, 12, 18.5, 15),
                                                       obox((swc[0], 21, swc[2]), rdir, tdir, 15, 21, 2),
                                                       obox((swc[0], 24, swc[2]), rdir, tdir, 9, 14, 4))),
                      ('Giac JST-XH 8P -> hop (uom)', box(-44, -38, 4, 10, -11.25, 11.25))] + pj1
    # ---- M1 turntable --------------------------------------------------------------------------------------------
    tt = u(cy(0, 0, 20.5, 26.5, 28), cy(0, 0, 26.5, 38, 8),
           box(-12, 12, 26.5, J2 - 13, PLATE0, HUB1),
           box(-12, 12, 26.5, J2, PLATE0, PLATE1), cz(0, J2, PLATE0, PLATE1, 12), shroud(0, J2, BACK))
    cuts, rib = hub_cuts((0, 17, 0), (0, 1, 0), BACK, 38.1 - 17)
    d(tt, *cuts)
    u(tt, rib)
    d(tt, *plate_cuts((0, J2, PLATE0), (0, 0, 1), BACK),
          cz(7, 31.5, HUB1 - 5, HUB1 + 0.1, 2.2), cz(-7, 31.5, HUB1 - 5, HUB1 + 0.1, 2.2),
          box(24, 28.2, 26, 26.6, -0.6, 0.6))
    cap2 = u(box(-12, 12, 26.5, J2, CAP0, CAP1), cz(0, J2, CAP0, CAP1, 12))
    d(cap2, cz(0, J2, CAP0 - 0.1, CAP1 + 0.1, 5.15), cz(7, 31.5, CAP0 - 0.1, CAP1 + 0.1, 1.7),
          cz(-7, 31.5, CAP0 - 0.1, CAP1 + 0.1, 1.7))
    pj2, sj2 = pot('J2', (0, J2, PLATE0), (0, 0, 1), BACK)
    parts['M1 Ban xoay'] = [('Ban xoay + ma J2', tt), ('Nap do J2 (in rieng, 2 x M3)', cap2), sj1] + pj2
    # ---- links ---------------------------------------------------------------------------------------------------
    pj3, sj3 = pot('J3', (0, J3, PLATE0), (0, 0, 1), DOWN)
    parts['M2 Khau 1 (57.5)'] = pitch_link('Khau 1 L1=57.5', J2, J3, DOWN, BACK, (80.0, 90.0)) + [sj2] + pj3
    pj4, sj4 = pot('J4', (0, J4, PLATE0), (0, 0, 1), DOWN)
    parts['M3 Khau 2 (60)'] = pitch_link('Khau 2 L2=60', J3, J4, DOWN, DOWN, (124.0, 130.0), S=34.0) + [sj3] + pj4
    # ---- M4 wrist + J5 cradle (pot slides in from -Z) ----------------------------------------------------------
    wr = u(cz(0, J4, HUB0, HUB1, 10), cz(0, J4, HUB1, CAP1 - 0.5, 5),
           box(0, 31, J4 - 7, J4 + 7, HUB0, HUB1), box(14, 31, J4 - 8.5, J4 + 8.5, HUB0, HUB1),
           cx(J4, 0, 30, 43, 12))
    cuts, rib = hub_cuts((0, J4, PLATE0), (0, 0, 1), DOWN, HUB1 + 0.1 - PLATE0)
    d(wr, *cuts)
    u(wr, rib)
    d(wr, cx(J4, 0, 31, 40, 9.0), box(31, 40, J4 - 9, J4 + 9, -12.1, 0),
          cx(J4, 0, 39.9, 43.1, 3.75), box(39.9, 43.1, J4 - 3.75, J4 + 3.75, -12.1, 0),
          box(39.9, 43.1, J4 - 1.5, J4 + 1.5, 0, 8.9))          # tab slot (+Z, opposite lugs), open to the U-slot
    pj5, sj5 = pot('J5', (40, J4, 0), (1, 0, 0), LEFT)
    parts['M4 Co tay (cam tay)'] = [('Co tay + hoc J5', wr), sj4] + pj5
    # ---- M5 knob ---------------------------------------------------------------------------------------------------
    kn = u(cx(J4, 0, 43.5, 61, 10), box(43.5, 61, J4 + 9, J4 + 11.5, -1, 1))
    cuts, rib = hub_cuts((40, J4, 0), (1, 0, 0), LEFT, 61.1 - 40)
    d(kn, *cuts)
    u(kn, rib)
    parts['M5 Num J5'] = [('Num xoay J5 (co gan chi huong)', kn), sj5]
    joints = [('Mimic J1 (de)', 'M0 De', 'M1 Ban xoay', 'Truc J1 (20, ranh xe)'),
              ('Mimic J2 (vai)', 'M1 Ban xoay', 'M2 Khau 1 (57.5)', 'Truc J2 (20, ranh xe)'),
              ('Mimic J3 (khuyu)', 'M2 Khau 1 (57.5)', 'M3 Khau 2 (60)', 'Truc J3 (20, ranh xe)'),
              ('Mimic J4 (co tay)', 'M3 Khau 2 (60)', 'M4 Co tay (cam tay)', 'Truc J4 (20, ranh xe)'),
              ('Mimic J5 (xoay)', 'M4 Co tay (cam tay)', 'M5 Num J5', 'Truc J5 (20, ranh xe)')]
    return parts, joints


PRINTED = ('De ', 'Ban xoay', 'Nap do', 'Khau ', 'Co tay +', 'Num xoay')


def _candidates(b, tried):
    out = []
    for e in b.edges:
        if e.length < 0.25 or e.faces.count != 2:
            continue
        bad = False
        for f in e.faces:
            g = f.geometry
            if isinstance(g, (adsk.core.Torus, adsk.core.NurbsSurface)):
                bad = True
            if isinstance(g, adsk.core.Cylinder) and g.radius < 0.7:
                bad = True
            if f.area < 0.08:
                bad = True
        if bad:
            continue
        ev = e.evaluator
        ok, t0, t1 = ev.getParameterExtents()
        ok, p = ev.getPointAtParameter((t0 + t1) / 2)
        key = (round(p.x, 2), round(p.y, 2), round(p.z, 2))
        if key in tried:
            continue
        n1 = e.faces.item(0).evaluator.getNormalAtPoint(p)[1]
        n2 = e.faces.item(1).evaluator.getNormalAtPoint(p)[1]
        if n1.angleTo(n2) < math.radians(20):
            tried.add(key)
            continue
        out.append((key, e))
    return out


def _fillet(fil, edges, r):
    col = adsk.core.ObjectCollection.create()
    for e in edges:
        col.add(e)
    try:
        fi = fil.createInput()
        fi.edgeSetInputs.addConstantRadiusEdgeSet(col, adsk.core.ValueInput.createByReal(r), False)
        fil.add(fi)
        return True
    except Exception:
        return False


def soften(comp, r=0.12, chunk=8):
    """Fillet the outside edges of printed bodies in small groups; a group that fails is retried edge by edge
    (r, then r/2). Holes, ribs, short and tangent edges are skipped."""
    fil = comp.features.filletFeatures
    done = []
    for name in [b.name for b in comp.bRepBodies if b.name.startswith(PRINTED)]:
        tried, good, bad = set(), 0, 0
        for _ in range(400):
            cands = _candidates(comp.bRepBodies.itemByName(name), tried)
            if not cands:
                break
            grp = cands[:chunk]
            if _fillet(fil, [e for k, e in grp], r):
                good += len(grp)
                tried.update(k for k, e in grp)
                continue
            k, e = grp[0]
            tried.add(k)
            if _fillet(fil, [e], r) or _fillet(fil, [e], r / 2):
                good += 1
            else:
                bad += 1
        done.append('%s: %d edges rounded, %d skipped' % (name, good, bad))
    return done


def build(fillet=True):
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    if des.parentDocument.name != 'FULL ASSEMBLE':
        raise Exception('wrong document: ' + des.parentDocument.name)
    root = des.rootComponent
    for n in OLD:
        o = root.occurrences.itemByName(n)
        if o:
            o.deleteMe()
    parts, joints = model()
    m = adsk.core.Matrix3D.create()
    m.translation = V(ORIGIN_MM[0] / 10, ORIGIN_MM[1] / 10, ORIGIN_MM[2] / 10)
    top = root.occurrences.addNewComponent(m)
    top.component.name = NAME
    occs = {}
    log = []
    for cname, bodies in parts.items():
        o = top.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        o.component.name = cname
        bf = o.component.features.baseFeatures.add()
        bf.startEdit()
        for bn, b in bodies:
            o.component.bRepBodies.add(b, bf).name = bn
        bf.finishEdit()
        if fillet:
            log += soften(o.component)
        occs[cname] = o
    for jn, parent, child, shaft in joints:
        sb = occs[child].bRepBodies.itemByName(shaft)
        edge = next(e for e in sb.edges if isinstance(e.geometry, adsk.core.Circle3D))
        geo = adsk.fusion.JointGeometry.createByCurve(edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
        ji = top.component.asBuiltJoints.createInput(occs[parent], occs[child], geo)
        ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        top.component.asBuiltJoints.add(ji).name = jn
    print('created', top.name, {k: len(v) for k, v in parts.items()}, 'joints', top.component.asBuiltJoints.count)
    print('fillets:', *log, sep='\n  ')


def _bodies():
    des = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    top = des.rootComponent.occurrences.itemByName(NAME + ':1')
    return des, top, {o.component.name: list(o.bRepBodies) for o in top.childOccurrences}


def _hit(movers, statics, m):
    vol, names = 0.0, set()
    for b in movers:
        t1 = tb.copy(b)
        if m is not None:
            tb.transform(t1, m)
        for c in statics:
            if not t1.boundingBox.intersects(c.boundingBox):
                continue
            t2 = tb.copy(t1)
            tb.booleanOperation(t2, tb.copy(c), adsk.fusion.BooleanTypes.IntersectionBooleanType)
            if t2.volume > 1e-3:
                vol += t2.volume * 1000
                names.add(b.name + ' x ' + c.name)
    return vol, names


def check():
    """Read-only: interference between the mimic's components and against everything else in the design."""
    des, top, comps = _bodies()
    names = list(comps)
    hits = []
    for i, a in enumerate(names):
        others = [b for n in names[i + 1:] for b in comps[n]]
        v, n = _hit(comps[a], others, None)
        if n:
            hits.append('%.1f mm3 %s' % (v, sorted(n)))
    rest = []
    def walk(o):
        if o.isLightBulbOn:
            rest.extend(b for b in o.bRepBodies if b.isVisible)
            for ch in o.childOccurrences:
                walk(ch)
    for o in des.rootComponent.occurrences:
        if o.name != top.name:
            walk(o)
    v, n = _hit([b for n_ in names for b in comps[n_]], rest, None)
    if n:
        hits.append('vs rest %.1f mm3 %s' % (v, sorted(n)))
    print('HITS' if hits else 'NO INTERFERENCE', *hits, sep='\n  ')
    bb = top.boundingBox
    print('bbox x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f' % (bb.minPoint.x * 10, bb.maxPoint.x * 10, bb.minPoint.y * 10,
                                                         bb.maxPoint.y * 10, bb.minPoint.z * 10, bb.maxPoint.z * 10))


ORDER = ['M0 De', 'M1 Ban xoay', 'M2 Khau 1 (57.5)', 'M3 Khau 2 (60)', 'M4 Co tay (cam tay)', 'M5 Num J5']


def sweep(angles=(-90, -55, -30, 30, 60, 90, 120)):
    """Read-only: rotate temp copies of everything above a pitch joint, test against everything below."""
    des, top, comps = _bodies()
    o0 = ORIGIN_MM
    for k, jy in ((2, J2), (3, J3), (4, J4)):
        lower = [b for n in ORDER[:k] for b in comps[n]]
        upper = [b for n in ORDER[k:] for b in comps[n]]
        res = []
        for ang in angles:
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.radians(ang), V(0, 0, 1), P(o0[0], o0[1] + jy, o0[2]))
            v, n = _hit(upper, lower, m)
            res.append('%+d:%s' % (ang, 'ok' if not n else '%.0fmm3 %s' % (v, sorted(n)[:2])))
        print('J%d' % k, ' | '.join(res))


def assembly():
    """Read-only: can each joint be put together? (1) the child slides off/on the shaft along the axis from the cap
    side, (2) the pot (without its nut) slides out of its plate/shroud. Cap off, nut off for these tests."""
    des, top, comps = _bodies()
    plan = [  # child comp, child body, parent comp, dir the child slides OFF, pot tag, dir the pot comes OUT
        ('M1 Ban xoay', 'Ban xoay + ma J2', 'M0 De', (0, 1, 0), 'J1', (0, -1, 0)),
        ('M2 Khau 1 (57.5)', 'Khau 1 L1=57.5', 'M1 Ban xoay', (0, 0, 1), 'J2', (0, 0, -1)),
        ('M3 Khau 2 (60)', 'Khau 2 L2=60', 'M2 Khau 1 (57.5)', (0, 0, 1), 'J3', (0, 0, -1)),
        ('M4 Co tay (cam tay)', 'Co tay + hoc J5', 'M3 Khau 2 (60)', (0, 0, 1), 'J4', (0, 0, -1)),
        ('M5 Num J5', 'Num xoay J5 (co gan chi huong)', 'M4 Co tay (cam tay)', (1, 0, 0), 'J5', (0, 0, -1)),
    ]
    for cc, cb, pc, ax, tag, pout in plan:
        child = [b for b in comps[cc] if b.name == cb]
        shaft = [b for b in comps[cc] if b.name.startswith('Truc ' + tag)]
        potb = [b for b in comps[pc] if (b.name.endswith(' ' + tag) or ' %s ' % tag in b.name
                                         or b.name.startswith('Chan %s ' % tag))
                and not b.name.startswith(('Dai oc',) + PRINTED)]
        host = [b for b in comps[pc] if b not in potb and not b.name.startswith(('Nap do', 'Dai oc'))]
        res = []
        for s in (3, 8, 14, 22):
            m = adsk.core.Matrix3D.create(); m.translation = V(ax[0] * s / 10, ax[1] * s / 10, ax[2] * s / 10)
            v, n = _hit(child, host + potb + shaft, m)
            res.append('%d:%s' % (s, 'ok' if not n else '%.0f %s' % (v, sorted(n)[:1])))
        res2 = []
        for s in (2, 6, 12, 25):
            m = adsk.core.Matrix3D.create(); m.translation = V(pout[0] * s / 10, pout[1] * s / 10, pout[2] * s / 10)
            v, n = _hit(potb + shaft, host, m)
            res2.append('%d:%s' % (s, 'ok' if not n else '%.0f %s' % (v, sorted(n)[:1])))
        print('%s: child slides off %s | pot+shaft out %s' % (tag, ' '.join(res), ' '.join(res2)))
