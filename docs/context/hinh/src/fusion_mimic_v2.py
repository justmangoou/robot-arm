# Fusion script (run inside Fusion via MCP, document "FULL ASSEMBLE"): mimic (master) arm v2, half size.
# Replaces the placeholder "Tay mimic (nua co)". Does not touch any other occurrence (big arm, hop...).
#
# Local frame of the mimic (mm): origin = base centre on the table, +Y up, +X = direction the tip points,
# +Z = right-hand side. All five pots sit on the LEFT side (-Z) so the wires run in one spiral wrap.
# Rest pose = like the big arm: L1 and L2 vertical, wrist horizontal toward +X.
#   J1 axis Y at (0,0)   J2 (0,50,0)   J3 (0,107.5,0)   J4 (0,167.5,0)   J5 axis X through J4 height
#   L1 = 57.5, L2 = 60, J4 -> end of J5 knob = 58.
# Each pitch joint (J2, J3, J4) is supported on BOTH sides:
#   -Z side: pot WH148 B10K, body outside the cheek, bushing through the cheek, nut inside;
#            the knurled shaft is pressed 8 mm into the child hub (cut the shaft to 15.5 mm from the body face).
#   +Z side: a separate printed cap (screwed to the parent after the hub is on the shaft) + M3 pivot screw
#            into a heat-set insert in the hub + 1 mm rubber washer = adjustable joint friction.
import adsk.core, adsk.fusion, math

NAME = 'Tay mimic v2 (nua co)'
OLD = ('Tay mimic (nua co):1', NAME + ':1')
ORIGIN_MM = (0.0, -10.0, 250.0)         # where the old placeholder stood (table at y = -10)
SHAFT = 15.5                             # pot shaft length after cutting, from the body face
J2, J3, J4 = 50.0, 107.5, 167.5          # pitch joint heights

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


def cz(x, y, z0, z1, r):                 # cylinder along Z
    return cyl((x, y, z0), (x, y, z1), r)


def cy(x, z, y0, y1, r):                 # cylinder along Y
    return cyl((x, y0, z), (x, y1, z), r)


def cx(y, z, x0, x1, r):                 # cylinder along X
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
    """WH148 B10K. face = centre of the body face the bushing comes out of, a = axis (body -> bushing),
    t = direction the 3 solder lugs point. Returns (fixed bodies, shaft body)."""
    w = cross(a, t)
    body = cyl(add(face, a, -7), face, 8.5)
    bush = d(cyl(face, add(face, a, 7), 3.5), cyl(add(face, a, -0.1), add(face, a, 7.1), 3.0))
    nut = d(cyl(add(face, a, 4), add(face, a, 6), 5.5), cyl(add(face, a, 3.9), add(face, a, 6.1), 3.5))
    back = add(face, a, -6.5)
    plate = obox(add(back, t, 10), t, w, 6, 12, 1)
    parts = [('Chiet ap ' + tag + ' WH148 B10K', body), ('Ren M7 ' + tag, bush), ('Dai oc M7 ' + tag, nut),
             ('Tam chan ' + tag, plate)]
    for k, n in ((-1, '3V3'), (0, tag), (1, 'GND')):
        parts.append(('Chan %s (%s)' % (tag, n), obox(add(add(back, t, 15), w, 5 * k), t, w, 4, 1.2, 0.6)))
    shaft = cyl(face, add(face, a, SHAFT), 3.0)
    return parts, ('Truc ' + tag + ' (cat con 15.5)', shaft)


def pitch_link(name, j0, j1, cap_screws, S=12.0):
    """Link from hub at height j0 (child of the joint below) to clevis at j1 (parent of the joint above)."""
    L = u(cz(0, j0, -6, 7, 10),
          box(-7, 7, j0, j0 + 13, -6, 7),
          box(-8, 8, j0 + 13, j1 - S, -13.5, 8),
          box(-12, 12, j1 - S, j1, -13.5, -9.5), cz(0, j1, -13.5, -9.5, 12))
    holes = [cz(0, j0, -6.1, 2, 3.0),                  # knurled shaft press hole
             cz(0, j0, 2.5, 7.1, 2.2),                 # M3 heat-set insert for the pivot screw
             cz(0, j1, -14, -9, 3.75)]                 # pot bushing
    holes += [cz(0, y, 3, 8.1, 2.2) for y in cap_screws]
    d(L, *holes)
    cap = u(box(-8, 8, cap_screws[0] - 4, j1, 8, 11), box(-12, 12, j1 - S, j1, 8, 11), cz(0, j1, 8, 11, 12))
    d(cap, cz(0, j1, 7.9, 11.1, 1.7), *[cz(0, y, 7.9, 11.1, 1.7) for y in cap_screws])
    return [(name, L), ('Nap do ' + name + ' (in rieng, 2 x M3)', cap)]


def model():
    """Return {component name: [(body name, temp body)]} in mimic-local mm, and joint data."""
    parts = {}
    LEFT = (0, 0, -1)
    # ---- M0 base -------------------------------------------------------------------------------------------
    base = d(cy(0, 0, 0, 20, 48), cy(0, 0, 0, 17, 42))
    u(base, cy(0, 0, 0, 17, 15), d(cy(0, 0, 20, 22.5, 27), cy(0, 0, 19.9, 22.6, 22)))
    rdir, tdir = (math.sqrt(.5), 0, -math.sqrt(.5)), (math.sqrt(.5), 0, math.sqrt(.5))
    sw_c = (36 * rdir[0], 0, 36 * rdir[2])
    d(base, cy(0, 0, -0.1, 17, 9.25),                                  # pot pocket, open from below
          box(-16, -6, 6, 17, -6, 6),                                  # lug slot -> cavity
          cy(0, 0, 16.5, 20.5, 3.75),                                  # bushing
          obox((sw_c[0], 18.5, sw_c[2]), rdir, tdir, 12.6, 18.8, 4),   # rocker switch cut-out (KCD1 19 x 13)
          cy(-32, -18.6, 16, 21, 5),                                   # wire wrap entry from the arm
          box(-48.5, -41.5, 4, 11, -12, 12),                           # JST-XH 8P window (back)
          box(41, 47, 19.4, 20.1, -0.6, 0.6))                          # J1 zero mark (+X)
    m0 = [('De (rong day, nhet tai trong)', base),
          ('Cong tac KCD1 ON-ON (uom)', u(obox((sw_c[0], 12.5, sw_c[2]), rdir, tdir, 12, 18.5, 15),
                                           obox((sw_c[0], 21, sw_c[2]), rdir, tdir, 15, 21, 2),
                                           obox((sw_c[0], 24, sw_c[2]), rdir, tdir, 9, 14, 4))),
          ('Giac JST-XH 8P -> hop (uom)', box(-44, -38, 4, 10, -11.25, 11.25))]
    pj1, sj1 = pot('J1', (0, 17, 0), (0, 1, 0), (-1, 0, 0))
    parts['M0 De'] = m0 + pj1
    # ---- M1 turntable (child of J1, parent of J2) ---------------------------------------------------------
    tt = u(cy(0, 0, 22.5, 28.5, 28), cy(0, 0, 28.5, 34, 8),
           box(-12, 12, 28.5, J2, -13.5, -9.5), cz(0, J2, -13.5, -9.5, 12))
    d(tt, cy(0, 0, 22.4, 25, 7.5), cy(0, 0, 25, 32.5, 3.0), cz(0, J2, -14, -9, 3.75),
          cy(6, 16, 24, 28.6, 2.2), cy(-6, 16, 24, 28.6, 2.2), box(24, 28.2, 28, 28.6, -0.6, 0.6))
    cap2 = u(box(-12, 12, 28.5, J2, 8, 11), cz(0, J2, 8, 11, 12), box(-10, 10, 28.5, 31.5, 11, 20))
    d(cap2, cz(0, J2, 7.9, 11.1, 1.7), cy(6, 16, 28.4, 31.6, 1.7), cy(-6, 16, 28.4, 31.6, 1.7))
    pj2, sj2 = pot('J2', (0, J2, -13.5), (0, 0, 1), (-1, 0, 0))
    parts['M1 Ban xoay'] = [('Ban xoay + ma J2', tt), ('Nap do J2 (in rieng, 2 x M3)', cap2), sj1] + pj2
    # ---- M2 L1, M3 L2 ----------------------------------------------------------------------------------------
    pj3, sj3 = pot('J3', (0, J3, -13.5), (0, 0, 1), (0, -1, 0))
    parts['M2 Khau 1 (57.5)'] = pitch_link('Khau 1 L1=57.5', J2, J3, (70.0, 85.0)) + [sj2] + pj3
    pj4, sj4 = pot('J4', (0, J4, -13.5), (0, 0, 1), (0, -1, 0))
    parts['M3 Khau 2 (60)'] = pitch_link('Khau 2 L2=60', J3, J4, (125.0, 130.0), S=34.0) + [sj3] + pj4
    # ---- M4 wrist (child of J4) + J5 cradle ------------------------------------------------------------------
    wr = u(cz(0, J4, -6, 7, 10), box(0, 30, J4 - 7, J4 + 7, -6, 7), box(14, 31, J4 - 8, J4 + 8, -9, 7.5),
           cx(J4, 0, 30, 44, 12))
    d(wr, cz(0, J4, -6.1, 2, 3.0), cz(0, J4, 2.5, 7.1, 2.2),
          cx(J4, 0, 31, 40, 9.25), box(31, 40, J4 - 9.25, J4 + 9.25, -13, 0),      # pot cradle, slides in from -Z
          cx(J4, 0, 39.9, 44.1, 3.75), box(39.9, 44.1, J4 - 3.75, J4 + 3.75, -13, 0))
    pj5, sj5 = pot('J5', (40, J4, 0), (1, 0, 0), LEFT)
    parts['M4 Co tay (cam tay)'] = [('Co tay + hoc J5', wr), sj4] + pj5
    # ---- M5 J5 knob ------------------------------------------------------------------------------------------
    kn = u(cx(J4, 0, 47.5, 58, 10), box(47.5, 58, J4 + 9, J4 + 11.5, -1, 1))
    d(kn, cx(J4, 0, 47.4, 55.5, 3.0))
    parts['M5 Num J5'] = [('Num xoay J5 (co gan chi huong)', kn), sj5]
    joints = [('Mimic J1 (de)', 'M0 De', 'M1 Ban xoay', 'Truc J1 (cat con 15.5)'),
              ('Mimic J2 (vai)', 'M1 Ban xoay', 'M2 Khau 1 (57.5)', 'Truc J2 (cat con 15.5)'),
              ('Mimic J3 (khuyu)', 'M2 Khau 1 (57.5)', 'M3 Khau 2 (60)', 'Truc J3 (cat con 15.5)'),
              ('Mimic J4 (co tay)', 'M3 Khau 2 (60)', 'M4 Co tay (cam tay)', 'Truc J4 (cat con 15.5)'),
              ('Mimic J5 (xoay)', 'M4 Co tay (cam tay)', 'M5 Num J5', 'Truc J5 (cat con 15.5)')]
    return parts, joints


def build():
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
    for cname, bodies in parts.items():
        o = top.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        o.component.name = cname
        bf = o.component.features.baseFeatures.add()
        bf.startEdit()
        for bn, b in bodies:
            o.component.bRepBodies.add(b, bf).name = bn
        bf.finishEdit()
        occs[cname] = o
    for jn, parent, child, shaft in joints:
        sb = occs[child].bRepBodies.itemByName(shaft)
        edge = None
        for e in sb.edges:
            if isinstance(e.geometry, adsk.core.Circle3D):
                edge = e
                break
        geo = adsk.fusion.JointGeometry.createByCurve(edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
        ji = top.component.asBuiltJoints.createInput(occs[parent], occs[child], geo)
        ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        top.component.asBuiltJoints.add(ji).name = jn
    print('created', top.name, {k: len(v) for k, v in parts.items()}, 'joints', top.component.asBuiltJoints.count)


def check():
    """Read-only: interference between the mimic's parts (different components) and against everything else."""
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    root = des.rootComponent
    top = root.occurrences.itemByName(NAME + ':1')
    mine = []
    for o in top.childOccurrences:
        mine += [(o.name, b) for b in o.bRepBodies]
    others = []
    def walk(o):
        if o.isLightBulbOn:
            others.extend(('X ' + o.name, b) for b in o.bRepBodies if b.isVisible)
            for ch in o.childOccurrences:
                walk(ch)
    for o in root.occurrences:
        if o.name != top.name:
            walk(o)
    hits = []
    for i, (oa, a) in enumerate(mine):
        for ob, b in mine[i + 1:] + others:
            if oa == ob or not a.boundingBox.intersects(b.boundingBox):
                continue
            t1 = tb.copy(a); t2 = tb.copy(b)
            tb.booleanOperation(t1, t2, adsk.fusion.BooleanTypes.IntersectionBooleanType)
            if t1.volume > 1e-3:
                hits.append('%s/%s x %s/%s: %.1f mm3' % (oa, a.name, ob, b.name, t1.volume * 1000))
    print('HITS' if hits else 'NO INTERFERENCE', *hits, sep='\n  ')
    bb = top.boundingBox
    print('bbox x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f' % (bb.minPoint.x * 10, bb.maxPoint.x * 10, bb.minPoint.y * 10,
                                                         bb.maxPoint.y * 10, bb.minPoint.z * 10, bb.maxPoint.z * 10))
    print('joints', [j.name for j in top.component.asBuiltJoints])


def sweep(angles=(-120, -90, -60, -30, 30, 60, 90, 120)):
    """Read-only: rotate temp copies of everything above a pitch joint and test against everything below.
    Joint angles are never set on the model (that hung Fusion before)."""
    app = adsk.core.Application.get()
    des = adsk.fusion.Design.cast(app.activeProduct)
    top = des.rootComponent.occurrences.itemByName(NAME + ':1')
    order = ['M0 De', 'M1 Ban xoay', 'M2 Khau 1 (57.5)', 'M3 Khau 2 (60)', 'M4 Co tay (cam tay)', 'M5 Num J5']
    bodies = {}
    for o in top.childOccurrences:
        bodies[o.component.name] = [b for b in o.bRepBodies]
    o0 = ORIGIN_MM
    for k, jy in ((2, J2), (3, J3), (4, J4)):
        lower = [b for n in order[:k] for b in bodies[n]]
        upper = [b for n in order[k:] for b in bodies[n]]
        res = []
        for ang in angles:
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.radians(ang), V(0, 0, 1), P(o0[0], o0[1] + jy, o0[2]))
            hit = 0.0
            names = set()
            for b in upper:
                t1 = tb.copy(b); tb.transform(t1, m)
                for c in lower:
                    if not t1.boundingBox.intersects(c.boundingBox):
                        continue
                    t2 = tb.copy(t1)
                    tb.booleanOperation(t2, tb.copy(c), adsk.fusion.BooleanTypes.IntersectionBooleanType)
                    if t2.volume > 1e-3:
                        hit += t2.volume * 1000
                        names.add(b.name + ' x ' + c.name)
            res.append('%+d:%s' % (ang, 'ok' if not names else '%.0fmm3 %s' % (hit, sorted(names)[:2])))
        print('J%d' % k, ' | '.join(res))