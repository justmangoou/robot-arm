# Fusion script (FULL ASSEMBLE): mimic arm v3 = the user's own arm scaled 1:2 (same shapes, same ratios),
# with WH148 B10K pots mounted the v2cd way. One component per joint, 2 bodies per component (printed + pot).
#
# Mimic-local frame = big-arm world frame x 0.5 (Y up, X toward the tip). Joint axes after scaling:
#   J1 Y through (0,0) | J2 Z at (0,51) | J3 Z at (0,111) | J4 Z at (0,171) | J5 X at (y 171, z 0)
# Pot mount (learned from v2cd): 3 mm plate with bushing hole D7.5 + tab slot 3 mm at r 6.9..8.9;
# the child has a D12.5 nut counterbore, a D7.5 journal riding on the bushing tip, then a D6.25 bore with a 0.5 mm
# rib that drops into the split slot of the full 20 mm knurled shaft. Rib drawn with the slot parallel to the lug
# row at mid travel (confirmed by the user), tab opposite the lugs.
# Servo pockets of the big arm are filled; a boss/cover is added where the 20 mm shaft or the pot body sticks out.
import adsk.core, adsk.fusion, math

NAME = 'Tay mimic (ban thu 1-2)'
OLD = ('Tay mimic (nua co):1', 'Tay mimic v2 (nua co):1', NAME + ':1')
K = 0.5
PLACE = (0.0, -8.5, 250.0)
SHAFT = 20.0
tb = adsk.fusion.TemporaryBRepManager.get()
DIFF = adsk.fusion.BooleanTypes.DifferenceBooleanType
UNION = adsk.fusion.BooleanTypes.UnionBooleanType

SRC = {
    'De': [('De:1/Main:1', 'Body2'), ('De:1/CHAN ROI x4:1', 'Chan 1 (in PETG)'), ('De:1/CHAN ROI x4:1', 'Chan 2 (in PETG)'),
           ('De:1/CHAN ROI x4:1', 'Chan 3 (in PETG)'), ('De:1/CHAN ROI x4:1', 'Chan 4 (in PETG)')],
    'Joint 1': [('joint 1:1/main:1', 'Body1')],
    'Joint 2': [('Joint2:1/JOINT 2 FIX:1', 'Body1')],
    'Joint 3': [('joint3:1/jOINT 3 FIX:1', 'Body1')],
    'Joint 4': [('Joint 4:1', 'Body1')],
    'Joint 5': [('Adapter multiboard J5:1', 'Adapter multiboard'),
                ('Dau hut J5 luon ong:1', 'Dau hut J5 luon ong (in PETG)')],
}
PRINT_NAME = {'De': 'De + 4 chan (in)', 'Joint 1': 'Vai J1 (in)', 'Joint 2': 'Khau 1 (in)', 'Joint 3': 'Khau 2 (in)',
              'Joint 4': 'Co tay (in)', 'Joint 5': 'Dau J5 / num xoay (in)'}
Y, Z, X = (0, 1, 0), (0, 0, 1), (1, 0, 0)
# pot: (tag, holder comp, child comp, face centre, axis body->bushing, lug dir, plate thickness)
POTS = [('J1', 'De', 'Joint 1', (0, 16, 0), Y, (-1, 0, 0), 3.5),
        ('J2', 'Joint 1', 'Joint 2', (0, 51, -3.5), Z, (0, -1, 0), 3.0),
        ('J3', 'Joint 2', 'Joint 3', (0, 111, 3.5), (0, 0, -1), (0, -1, 0), 3.0),
        ('J4', 'Joint 4', 'Joint 3', (0, 171, 3.5), (0, 0, -1), (0, -1, 0), 3.0),     # pot rides in the wrist
        ('J5', 'Joint 4', 'Joint 5', (26.5, 171, 0), X, (0, 1, 0), 3.0)]               # lugs up


def P(x, y, z):
    return adsk.core.Point3D.create(x / 10, y / 10, z / 10)


def V(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


def box(x0, x1, y0, y1, z0, z1):
    x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
    return tb.createBox(adsk.core.OrientedBoundingBox3D.create(P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2),
                                                               V(1, 0, 0), V(0, 1, 0), (x1 - x0) / 10, (y1 - y0) / 10, (z1 - z0) / 10))


def obox(c, ldir, wdir, l, w, h):
    return tb.createBox(adsk.core.OrientedBoundingBox3D.create(P(*c), V(*ldir), V(*wdir), l / 10, w / 10, h / 10))


def cyl(p0, p1, r):
    return tb.createCylinderOrCone(P(*p0), r / 10, P(*p1), r / 10)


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


def along(face, a, s0, s1, r):
    return cyl(add(face, a, s0), add(face, a, s1), r)


def pot_body(face, a, t, th=3.0):
    """One body: WH148 body + tab + bushing + M7 nut + lugs + 20 mm split shaft."""
    w = cross(a, t)
    b = along(face, a, -7, 0, 8.5)
    back = add(face, a, -6.5)
    u(b, obox(add(add(face, t, -7.9), a, 0.75), t, w, 1.2, 2.4, 1.5),
      d(along(face, a, 0, 7, 3.5), along(face, a, -0.1, 7.1, 3.0)),
      d(along(face, a, th, th + 2, 5.75), along(face, a, th - 0.1, th + 2.1, 3.5)),
      obox(add(back, t, 10), t, w, 6, 12, 1),
      *[obox(add(add(back, t, 15), w, 5 * k), t, w, 4, 1.2, 0.6) for k in (-1, 0, 1)],
      d(along(face, a, 0, SHAFT, 3.0), obox(add(face, a, SHAFT - 4), a, t, 8.2, 1.0, 6.6)))
    return b


def find(root, path, body):
    coll, occ = root.occurrences, None
    for part in path.split('/'):
        occ = coll.itemByName(part)
        coll = occ.childOccurrences
    return occ.bRepBodies.itemByName(body)


def scaled(b):
    t = tb.copy(b)
    m = adsk.core.Matrix3D.create()
    m.setCell(0, 0, K); m.setCell(1, 1, K); m.setCell(2, 2, K)
    tb.transform(t, m)
    return t


def model(root):
    pr = {}
    for cname, srcs in SRC.items():
        body = None
        for path, bn in srcs:
            t = scaled(find(root, path, bn))
            body = t if body is None else u(body, t)
        pr[cname] = body
    # ---- fill the servo / bearing pockets of the big arm around each joint axis ---------------------------------
    u(pr['De'], cyl((0, 16, 0), (0, 19.5, 0), 8))
    u(pr['Joint 1'], cyl((0, 21.5, 0), (0, 37, 0), 6.5), cyl((0, 51, -7.5), (0, 51, -0.5), 9))
    u(pr['Joint 2'], cyl((0, 51, 0.5), (0, 51, 9), 9), cyl((0, 111, 0.5), (0, 111, 7), 9))
    u(pr['Joint 3'], cyl((0, 111, -7), (0, 111, -0.5), 9), cyl((0, 171, -7), (0, 171, -0.5), 9))
    u(pr['Joint 4'], cyl((0, 171, 0.5), (0, 171, 10), 9), cyl((26.5, 171, 0), (29.5, 171, 0), 9.5))
    u(pr['Joint 5'], cyl((32, 171, 0), (47, 171, 0), 5))
    # ---- bosses where the 20 mm shaft leaves the child, covers where the pot body sticks out --------------------
    u(pr['Joint 2'], cyl((0, 51, 8.5), (0, 51, 17.5), 7))                       # J2 shaft cover (outside, +Z)
    u(pr['Joint 3'], cyl((0, 111, -6.5), (0, 111, -17.5), 7))                   # J3 shaft cover (-Z)
    u(pr['Joint 3'], cyl((0, 171, -6.5), (0, 171, -17.5), 7))                   # J4 shaft cover (-Z)
    u(pr['Joint 2'], d(cyl((0, 111, 3.5), (0, 111, 11.5), 11), cyl((0, 111, 3.4), (0, 111, 11.6), 8.9)))   # J3 pot cover
    u(pr['Joint 4'], d(cyl((0, 171, 3.5), (0, 171, 11.5), 11), cyl((0, 171, 3.4), (0, 171, 11.6), 8.9)))   # J4 pot cover
    # ---- pot seats in the holder, keyed hubs in the child ------------------------------------------------------
    pots = {}
    for tag, holder, child, face, a, t, th in POTS:
        w = cross(a, t)
        d(pr[holder],
          along(face, a, -30.0 if tag == 'J1' else -7.6, 0.0, 8.9),             # pot body seat (J1: open to the bottom)
          along(face, a, -0.1, th + 0.1, 3.75),                                  # bushing hole
          along(face, a, th, th + 2.3, 6.25),                                    # room for the M7 nut
          obox(add(add(face, t, -7.9), a, th / 2), t, w, 2.0, 3.0, th + 0.4),     # anti-rotation tab slot
          obox(add(add(face, t, 12.75), a, -4.65), t, w, 11.5, 13, 9.7))             # lug exit
        hub = [along(face, a, th + 0.4, th + 3.0, 6.25),                         # nut counterbore
               along(face, a, th + 2.9, 7.6, 3.75),                              # journal on the bushing tip
               along(face, a, 7.5, SHAFT + 0.6, 3.125)]                          # keyed bore
        d(pr[child], *hub)
        u(pr[child], obox(add(face, a, (13 + SHAFT + 0.6) / 2), a, t, SHAFT + 0.6 - 13, 0.5, 6.4))   # rib
        pots[tag] = (holder, pot_body(face, a, t, th))
    # J5: pot slides into the wrist from the top (+Y), lugs up; tab slot opens into the U-slot
    d(pr['Joint 4'], box(18.9, 26.5, 171, 171 + 15, -8.9, 8.9), box(26.4, 29.6, 171, 171 + 15, -3.75, 3.75),
      box(26.4, 29.6, 171 - 8.9, 171, -1.5, 1.5))
    return pr, pots


JOINTS = [('Mimic J1 (de)', 'De', 'Joint 1', 'J1'), ('Mimic J2 (vai)', 'Joint 1', 'Joint 2', 'J2'),
          ('Mimic J3 (khuyu)', 'Joint 2', 'Joint 3', 'J3'), ('Mimic J4 (co tay)', 'Joint 3', 'Joint 4', 'J4'),
          ('Mimic J5 (xoay)', 'Joint 4', 'Joint 5', 'J5')]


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
    pr, pots = model(root)
    m = adsk.core.Matrix3D.create()
    m.translation = V(PLACE[0] / 10, PLACE[1] / 10, PLACE[2] / 10)
    top = root.occurrences.addNewComponent(m)
    top.component.name = NAME
    occs = {}
    for cname in SRC:
        o = top.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        o.component.name = 'Mimic ' + cname
        bf = o.component.features.baseFeatures.add()
        bf.startEdit()
        o.component.bRepBodies.add(pr[cname], bf).name = PRINT_NAME[cname]
        for tag, (holder, pb) in pots.items():
            if holder == cname:
                o.component.bRepBodies.add(pb, bf).name = 'Chiet ap %s WH148 B10K' % tag
        bf.finishEdit()
        occs[cname] = o
    for jn, parent, child, tag in JOINTS:
        holder = [p[1] for p in POTS if p[0] == tag][0]
        pb = occs[holder].bRepBodies.itemByName('Chiet ap %s WH148 B10K' % tag)
        edge = next(e for e in pb.edges if isinstance(e.geometry, adsk.core.Circle3D)
                    and abs(e.geometry.radius - 0.35) < 1e-4)
        geo = adsk.fusion.JointGeometry.createByCurve(edge, adsk.fusion.JointKeyPointTypes.CenterKeyPoint)
        ji = top.component.asBuiltJoints.createInput(occs[parent], occs[child], geo)
        ji.setAsRevoluteJointMotion(adsk.fusion.JointDirections.ZAxisJointDirection)
        top.component.asBuiltJoints.add(ji).name = jn
    print('created', top.name, [(o.component.name, o.bRepBodies.count) for o in top.childOccurrences],
          'joints', top.component.asBuiltJoints.count)


# ---------------------------------------------------------------- read-only checks ---------------------------------
ORDER = ['Mimic De', 'Mimic Joint 1', 'Mimic Joint 2', 'Mimic Joint 3', 'Mimic Joint 4', 'Mimic Joint 5']


def _comps():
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
    des, top, comps = _comps()
    hits = []
    for i, a in enumerate(ORDER):
        v, n = _hit(comps[a], [b for x in ORDER[i + 1:] for b in comps[x]], None)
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
    v, n = _hit([b for x in ORDER for b in comps[x]], rest, None)
    if n:
        hits.append('vs rest %.1f mm3 %s' % (v, sorted(n)))
    for x in ORDER:                                      # each pot against the part that holds it
        pots = [b for b in comps[x] if b.name.startswith('Chiet ap ')]
        v, n = _hit(pots, [b for b in comps[x] if b.name.endswith('(in)')], None)
        if n:
            hits.append('own %.1f mm3 %s' % (v, sorted(n)))
    print('HITS' if hits else 'NO INTERFERENCE', *hits, sep='\n  ')


def _world(p):
    return tuple(p[i] + PLACE[i] for i in range(3))


def _strip(potb, tag, shaft=True, nut=False):
    """Temp copy of a pot body without its shaft (it turns with the hub in reality) and/or without its nut."""
    face, a, th = [(p[3], p[4], p[6]) for p in POTS if p[0] == tag][0]
    fw = _world(face)
    t = tb.copy(potb)
    if shaft:
        d(t, along(fw, a, th + 0.05, SHAFT + 1, 3.3))
    if nut:
        d(t, along(fw, a, th - 0.05, th + 2.1, 5.9))
    return t


class _Tmp:
    def __init__(self, body, name):
        self.b, self.name = body, name
        self.boundingBox = body.boundingBox


def _hit2(movers, statics, m):
    """Like _hit but items may be (temp body, name) wrappers."""
    vol, names = 0.0, set()
    for b in movers:
        src = b.b if isinstance(b, _Tmp) else b
        t1 = tb.copy(src)
        if m is not None:
            tb.transform(t1, m)
        for c in statics:
            cs = c.b if isinstance(c, _Tmp) else c
            if not t1.boundingBox.intersects(cs.boundingBox):
                continue
            t2 = tb.copy(t1)
            tb.booleanOperation(t2, tb.copy(cs), adsk.fusion.BooleanTypes.IntersectionBooleanType)
            if t2.volume > 1e-3:
                vol += t2.volume * 1000
                names.add(b.name + ' x ' + c.name)
    return vol, names


def _stripped(comps, names):
    out = []
    for n in names:
        for b in comps[n]:
            if b.name.startswith('Chiet ap '):
                out.append(_Tmp(_strip(b, b.name.split()[2]), b.name))
            else:
                out.append(b)
    return out


def sweep(angles=(-90, -60, -55, -30, 30, 60, 90, 120)):
    """Rotate temp copies of everything above a pitch joint, test against everything below (shafts left out)."""
    des, top, comps = _comps()
    for k, jy in ((2, 51.0), (3, 111.0), (4, 171.0)):
        lower = _stripped(comps, ORDER[:k])
        upper = _stripped(comps, ORDER[k:])
        res = []
        for ang in angles:
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.radians(ang), V(0, 0, 1), P(PLACE[0], PLACE[1] + jy, PLACE[2]))
            v, n = _hit2(upper, lower, m)
            res.append('%+d:%s' % (ang, 'ok' if not n else '%.0fmm3 %s' % (v, sorted(n)[:2])))
        print('J%d' % k, ' | '.join(res))


def assembly():
    """(1) the hub part slides off the shaft along the axis; (2) the pot (nut removed) slides out of its seat."""
    des, top, comps = _comps()
    out_dir = {'J5': (0, 1, 0)}
    for tag, holder, hub, face, a, t, th in POTS:
        hc, uc = 'Mimic ' + holder, 'Mimic ' + hub
        potb = [b for b in comps[hc] if b.name.startswith('Chiet ap ' + tag)][0]
        host = [b for b in comps[hc] if b.name.endswith('(in)')]
        hub_b = [b for b in comps[uc] if b.name.endswith('(in)')]
        res = []
        for s in (4, 10, 16, 24):
            m = adsk.core.Matrix3D.create(); m.translation = V(a[0] * s / 10, a[1] * s / 10, a[2] * s / 10)
            v, n = _hit2(hub_b, host + [_Tmp(tb.copy(potb), potb.name)], m)
            res.append('%d:%s' % (s, 'ok' if not n else '%.0f %s' % (v, sorted(n)[:1])))
        od = out_dir.get(tag, tuple(-x for x in a))
        pn = _Tmp(_strip(potb, tag, shaft=False, nut=True), potb.name)
        res2 = []
        for s in (3, 8, 15, 25):
            m = adsk.core.Matrix3D.create(); m.translation = V(od[0] * s / 10, od[1] * s / 10, od[2] * s / 10)
            v, n = _hit2([pn], host, m)
            res2.append('%d:%s' % (s, 'ok' if not n else '%.0f %s' % (v, sorted(n)[:1])))
        print('%s: hub off %s | pot out %s' % (tag, ' '.join(res), ' '.join(res2)))
