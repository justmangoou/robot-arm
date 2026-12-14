# Fusion script (run inside Fusion via MCP): board 2 (2 x ADS1115) in the "hop" design.
# Board 5x7 cut 1.2 mm at the column-23 end. Top view: rows -> -x (row 17 = 4P/JST side, toward Ha ap),
# columns -> +z (column 0 toward ESP32 / board 1). 90 deg clockwise from the drawing, not mirrored.
# Units in this file: mm (converted to cm for the API).
import adsk.core, adsk.fusion

P = 2.54
def zc(c): return 60.0 + c * P            # column c -> z
def xr(r): return 146.6 - r * P           # row r -> x
NAME = 'Mach 2 ADS1115 (5x7, tay master)'


def build():
    app = adsk.core.Application.get()
    d = adsk.fusion.Design.cast(app.activeProduct)
    if d.parentDocument.name != 'hop':
        raise Exception('wrong document: ' + d.parentDocument.name)
    root = d.rootComponent
    for n in ('Mach 2 ADS1115 (tay master):1', NAME + ':1'):
        o = root.occurrences.itemByName(n)
        if o:
            o.deleteMe()
    tb = adsk.fusion.TemporaryBRepManager.get()

    def box(x0, x1, y0, y1, z0, z1):
        x0, x1 = sorted((x0, x1)); y0, y1 = sorted((y0, y1)); z0, z1 = sorted((z0, z1))
        c = adsk.core.Point3D.create((x0 + x1) / 20, (y0 + y1) / 20, (z0 + z1) / 20)
        ob = adsk.core.OrientedBoundingBox3D.create(c, adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
                                                    (x1 - x0) / 10, (y1 - y0) / 10, (z1 - z0) / 10)
        return tb.createBox(ob)

    def cyl(x, z, y0, y1, r):
        return tb.createCylinderOrCone(adsk.core.Point3D.create(x / 10, y0 / 10, z / 10), r / 10,
                                       adsk.core.Point3D.create(x / 10, y1 / 10, z / 10), r / 10)

    parts = [('Board 5x7 cat 1.2 mm (50 x 68.8)', box(100, 150, 6, 7.6, 54.2, 123.0))]
    for i, (x, z) in enumerate([(102.6, 57.0), (147.4, 57.0), (102.6, 120.0), (147.4, 120.0)]):
        b = cyl(x, z, 0, 6, 3.5)
        tb.booleanOperation(b, cyl(x, z, -1, 7, 2.2), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        parts.append(('Cot M3 %d (lo insert 4.4)' % (i + 1), b))
    for n, c0, c1 in (('#1 0x48', 1, 10), ('#2 0x49', 13, 22)):
        parts.append(('Header cai 10P ' + n, box(xr(6) - 1.25, xr(6) + 1.25, 7.6, 16.1, zc(c0 - 0.5), zc(c1 + 0.5))))
        parts.append(('ADS1115 ' + n + ' (28 x 17.5)', box(xr(-0.57), xr(6.88), 16.1, 17.7, zc(c0 - 1.16), zc(c1 + 1.22))))
        parts.append(('Chip ADS ' + n, box(xr(1.5) - 1.5, xr(1.5) + 1.5, 17.7, 18.8, zc(c1 - 1.2) - 1.5, zc(c1 - 1.2) + 1.5)))
    for c, j in ((7, 'J4'), (8, 'J3'), (9, 'J2'), (10, 'J1')):
        parts.append(('Tu 104 ' + j, box(xr(9) - 2.0, xr(9) + 2.0, 7.6, 12.6, zc(c) - 1.1, zc(c) + 1.1)))
    parts.append(('Tu 104 J5', box(xr(12) - 1.1, xr(12) + 1.1, 7.6, 12.6, zc(22.5) - 1.8, zc(22.5) + 1.8)))
    parts.append(('Header duc 4P -> ESP32 (3V3 GND SCL SDA)', box(xr(17) - 1.25, xr(17) + 1.25, 7.6, 16.1, zc(0.5), zc(4.5))))
    mid = (zc(7) + zc(14)) / 2
    parts.append(('Giac JST-XH 8P -> tay master', box(100.6, 106.4, 7.6, 14.6, mid - 11.25, mid + 11.25)))

    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = NAME
    if d.designType == adsk.fusion.DesignTypes.ParametricDesignType:
        bf = comp.features.baseFeatures.add()
        bf.startEdit()
        for n, b in parts:
            comp.bRepBodies.add(b, bf).name = n
        bf.finishEdit()
    else:
        for n, b in parts:
            comp.bRepBodies.add(b).name = n

    # interference vs every other visible body
    mine = [b for b in occ.bRepBodies]
    others = []
    def walk(o):
        if o.isLightBulbOn and o.name != occ.name:
            others.extend(o.bRepBodies)
            for ch in o.childOccurrences:
                walk(ch)
    for o in root.occurrences:
        walk(o)
    hits = []
    for a in mine:
        for b in others:
            if not a.boundingBox.intersects(b.boundingBox):
                continue
            t1 = tb.copy(a); t2 = tb.copy(b)
            tb.booleanOperation(t1, t2, adsk.fusion.BooleanTypes.IntersectionBooleanType)
            if t1.volume > 1e-6:
                hits.append('%s x %s: %.1f mm3' % (a.name, b.name, t1.volume * 1000))
    print('created', occ.name, len(mine), 'bodies')
    print('HITS' if hits else 'no interference', *hits, sep='\n  ')
    bb = occ.boundingBox
    print('bbox x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f' % (bb.minPoint.x * 10, bb.maxPoint.x * 10, bb.minPoint.y * 10, bb.maxPoint.y * 10, bb.minPoint.z * 10, bb.maxPoint.z * 10))
