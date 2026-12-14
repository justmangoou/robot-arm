# Fusion script (run inside Fusion via MCP), document "FULL ASSEMBLE":
# adds WH148 details (terminal board + 3 pins 5 mm pitch, M7 nut + washer) to the 5 placeholder pots
# of "Tay mimic (nua co)". Shaft 20 mm from body face is already modelled (Truc Jx).
# Only ADDS bodies inside each link's own base feature; nothing existing is deleted or moved.
# The terminal direction is chosen automatically: first radial direction with no interference.
import adsk.core, adsk.fusion

# pot name -> (owner occurrence, axis index 0=x 1=y 2=z, body-face coordinate, sign from body face toward shaft)
POTS = {
    'Chiet ap J1 WH148 (uom)': ('M0 De (co dinh):1', 1, 22.0, +1),
    'Chiet ap J2 WH148 (uom)': ('M1 Ban xoay J1:1', 2, 266.0, -1),
    'Chiet ap J3 WH148 (uom)': ('M2 Khau 1 (57.5):1', 2, 258.0, -1),
    'Chiet ap J4 WH148 (uom)': ('M3 Khau 2 (60):1', 2, 250.0, -1),
    'Chiet ap J5 WH148 (uom)': ('M4 Co tay:1', 0, 30.0, -1),
}
R_BODY = 8.5


def build(apply=True):
    app = adsk.core.Application.get()
    d = adsk.fusion.Design.cast(app.activeProduct)
    if not d.parentDocument.name.startswith('FULL ASSEMBLE'):
        raise Exception('wrong document ' + d.parentDocument.name)
    root = d.rootComponent
    mimic = [o for o in root.occurrences if o.name.startswith('Tay mimic')][0]
    tb = adsk.fusion.TemporaryBRepManager.get()
    all_bodies = []
    for o in mimic.childOccurrences:
        all_bodies.extend(o.bRepBodies)
    big = [b for o in root.occurrences if o.isLightBulbOn and o.name != mimic.name for b in o.bRepBodies]

    def V(ax, val, base):
        p = list(base); p[ax] = val; return p

    def box3(lo, hi):
        lo2 = [min(a, b) for a, b in zip(lo, hi)]; hi2 = [max(a, b) for a, b in zip(lo, hi)]
        c = adsk.core.Point3D.create(*[(a + b) / 20 for a, b in zip(lo2, hi2)])
        ob = adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                    (hi2[0] - lo2[0]) / 10, (hi2[1] - lo2[1]) / 10, (hi2[2] - lo2[2]) / 10)
        return tb.createBox(ob)

    def cyl(p0, p1, r):
        return tb.createCylinderOrCone(adsk.core.Point3D.create(*[v / 10 for v in p0]), r / 10,
                                       adsk.core.Point3D.create(*[v / 10 for v in p1]), r / 10)

    def clash(tmp, skip):
        for b in all_bodies + big:
            if b.name in skip:
                continue
            bb = b.boundingBox
            t = tb.copy(tmp)
            # quick bbox test
            tbb = t.boundingBox
            if not tbb.intersects(bb):
                continue
            t2 = tb.copy(b)
            tb.booleanOperation(t, t2, adsk.fusion.BooleanTypes.IntersectionBooleanType)
            if t.volume > 1e-7:
                return b.name
        return None

    report = []
    for pname, (oname, ax, face, s) in POTS.items():
        occ = mimic.childOccurrences.itemByName(oname)
        pot = [b for b in occ.bRepBodies if b.name == pname][0]
        bb = pot.boundingBox
        ctr = [(bb.minPoint.x + bb.maxPoint.x) * 5, (bb.minPoint.y + bb.maxPoint.y) * 5, (bb.minPoint.z + bb.maxPoint.z) * 5]
        back = face - s * 7.0                     # rear of the can
        others = [i for i in range(3) if i != ax]
        new = []
        # nut + washer on the bushing: wall 4 mm then washer 0.5 + nut 2 mm
        n0 = face + s * 4.0
        washer = cyl(V(ax, n0, ctr), V(ax, n0 + s * 0.5, ctr), 6.0)
        tb.booleanOperation(washer, cyl(V(ax, n0 - s, ctr), V(ax, n0 + s * 1.5, ctr), 3.6), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        nut = cyl(V(ax, n0 + s * 0.5, ctr), V(ax, n0 + s * 2.5, ctr), 5.6)
        tb.booleanOperation(nut, cyl(V(ax, n0 - s, ctr), V(ax, n0 + s * 3.5, ctr), 3.5), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        skipn = {pname, 'Truc ' + pname.split()[2]}
        nut_hit = clash(nut, skipn) or clash(washer, skipn)
        if not nut_hit:
            new += [('Long den M7 ' + pname.split()[2], washer), ('Dai oc M7 ' + pname.split()[2], nut)]
        # terminal board + 3 pins, radial; try 4 directions
        chosen = None
        for rd, sg in ((others[0], -1), (others[0], +1), (others[1], -1), (others[1], +1)):
            w = [i for i in others if i != rd][0]
            lo = list(ctr); hi = list(ctr)
            lo[ax], hi[ax] = back, back + s * 1.6           # phenolic board at the rear of the can
            lo[rd], hi[rd] = ctr[rd] + sg * (R_BODY - 2.0), ctr[rd] + sg * (R_BODY + 4.5)
            lo[w], hi[w] = ctr[w] - 7.0, ctr[w] + 7.0
            plate = box3(lo, hi)
            pins = []
            for k in (-5.0, 0.0, 5.0):
                lo = list(ctr); hi = list(ctr)
                lo[ax], hi[ax] = back + s * 0.3, back + s * 1.1
                lo[rd], hi[rd] = ctr[rd] + sg * (R_BODY + 4.5), ctr[rd] + sg * (R_BODY + 10.5)
                lo[w], hi[w] = ctr[w] + k - 0.6, ctr[w] + k + 0.6
                pins.append(box3(lo, hi))
            hit = clash(plate, skipn) or next((h for h in (clash(p, skipn) for p in pins) if h), None)
            if not hit:
                chosen = ('xyz'[rd], '+' if sg > 0 else '-', plate, pins)
                break
        if chosen:
            j = pname.split()[2]
            new.append(('Tam chan ' + j, chosen[2]))
            for i, p in enumerate(chosen[3]):
                new.append(('Chan %d %s (%s)' % (i + 1, j, ('GND', 'Jx', '3V3')[i]), p))
        report.append('%s: nut %s, chan han %s' % (pname.split()[2], 'OK' if not nut_hit else 'BO (cham ' + nut_hit + ')',
                                                    (chosen[1] + chosen[0]) if chosen else 'KHONG DAT DUOC'))
        if apply and new:
            comp = occ.component
            bf = comp.features.baseFeatures.item(0)
            # bodies are built in world space; bring them into the component's own space
            inv = occ.transform2.copy(); inv.invert()
            bf.startEdit()
            for n, b in new:
                tb.transform(b, inv)
                comp.bRepBodies.add(b, bf).name = n
            bf.finishEdit()
    print('\n'.join(report))
