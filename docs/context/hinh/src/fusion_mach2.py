# Fusion script (run inside Fusion via MCP): board 2 (2 x ADS1115) in the "hop" design.
# Follows hinh/06_mach2_tren_sau_v3.webp: board 5x7 standing "doc", 18 columns x 24 rows, no caps,
# 4 wires to board 1 at column 17 rows 0..3, 8-wire master cable soldered at row 19 columns 8..15.
# Board turned 180 deg from the TOP drawing (not mirrored): empty rows 22-23 sit under the overhang of board 1's
# PCB envelope, the 8-wire cable at row 19 lines up with the existing right-wall slot (z 55..85), the 4 wires at
# column 17 rows 0..3 rise freely near the back wall. Column c -> -x, row r -> -z.
# Units in this file: mm (converted to cm for the API).
import adsk.core, adsk.fusion

P = 2.54
X0, Z0 = 100.0, 53.0                      # board corner (min x, min z)
W, L = 50.0, 70.0
MX = (W - 17 * P) / 2                     # 3.41 mm edge -> column 0
MZ = (L - 23 * P) / 2                     # 5.79 mm edge -> row 0
def xc(c): return X0 + W - MX - c * P
def zr(r): return Z0 + L - MZ - r * P
NAME = 'Mach 2 ADS1115 (5x7 doc, tay master)'
OLD = ('Mach 2 ADS1115 (tay master):1', 'Mach 2 ADS1115 (5x7, tay master):1', NAME + ':1')


def build():
    app = adsk.core.Application.get()
    d = adsk.fusion.Design.cast(app.activeProduct)
    if d.parentDocument.name != 'hop':
        raise Exception('wrong document: ' + d.parentDocument.name)
    root = d.rootComponent
    for n in OLD:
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

    parts = [('Board 5x7 dat doc (18 cot x 24 hang)', box(X0, X0 + W, 6, 7.6, Z0, Z0 + L))]
    for i, (x, z) in enumerate([(X0 + 2.6, Z0 + 2.8), (X0 + W - 2.6, Z0 + 2.8),
                                (X0 + 2.6, Z0 + L - 2.8), (X0 + W - 2.6, Z0 + L - 2.8)]):
        b = cyl(x, z, 0, 6, 3.0)
        tb.booleanOperation(b, cyl(x, z, -1, 7, 2.2), adsk.fusion.BooleanTypes.DifferenceBooleanType)
        parts.append(('Cot M3 %d (D6, lo insert 4.4)' % (i + 1), b))
    # two modules, pins at row 7 (#1) and row 15 (#2), columns 1..10; module body extends toward row 0
    for n, pr in (('#1 0x48', 7), ('#2 0x49', 15)):
        parts.append(('Header cai 10P ' + n + ' (hang %d, cot 1-10)' % pr,
                      box(xc(0.5), xc(10.5), 7.6, 16.1, zr(pr) - 1.25, zr(pr) + 1.25)))
        parts.append(('ADS1115 ' + n + ' (28 x 17)', box(xc(-0.16), xc(11.22), 16.1, 17.7, zr(pr - 6.57), zr(pr + 0.88))))
        parts.append(('Chip ADS ' + n, box(xc(8.4) - 1.5, xc(8.4) + 1.5, 17.7, 18.8, zr(pr - 3.2) - 1.5, zr(pr - 3.2) + 1.5)))
    # wire stubs on the top side (mark where to solder)
    for r, n in ((0, '3V3'), (1, 'GND'), (2, 'SDA -> G6'), (3, 'SCL -> G7')):
        parts.append(('Day sang mach 1: ' + n + ' (cot 17, hang %d)' % r, cyl(xc(17), zr(r), 7.6, 11.6, 0.7)))
    for c, n in zip(range(8, 16), ('1 GND', '2 SW', '3 J5', '4 J4', '5 J3', '6 J2', '7 J1', '8 3V3')):
        parts.append(('Cap tay chu soi ' + n + ' (hang 19, cot %d)' % c, cyl(xc(c), zr(19), 7.6, 11.6, 0.7)))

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
    print('created', occ.name, len(parts), 'bodies')


def check():
    """Read-only: interference of board 2 against every other visible body (and itself), small gaps."""
    app = adsk.core.Application.get()
    d = adsk.fusion.Design.cast(app.activeProduct)
    root = d.rootComponent
    occ = root.occurrences.itemByName(NAME + ':1')
    tb = adsk.fusion.TemporaryBRepManager.get()
    mine = list(occ.bRepBodies)
    others = []
    def walk(o):
        if o.isLightBulbOn and o.name != occ.name:
            others.extend(b for b in o.bRepBodies if b.isVisible)
            for ch in o.childOccurrences:
                walk(ch)
    for o in root.occurrences:
        walk(o)
    hits = []
    for i, a in enumerate(mine):
        for b in others + mine[i + 1:]:
            if not a.boundingBox.intersects(b.boundingBox):
                continue
            t1 = tb.copy(a); t2 = tb.copy(b)
            tb.booleanOperation(t1, t2, adsk.fusion.BooleanTypes.IntersectionBooleanType)
            if t1.volume > 1e-6:
                hits.append('%s x %s: %.2f mm3' % (a.name, b.name, t1.volume * 1000))
    print('HITS' if hits else 'NO INTERFERENCE (incl. own parts)', *hits, sep='\n  ')
    mm = app.measureManager
    for b in others:
        for a in mine:
            if a.name.startswith(('ADS1115', 'Board', 'Cot')):
                r = mm.measureMinimumDistance(a, b).value * 10
                if r < 3:
                    print('gap %.2f mm: %s <-> %s' % (r, a.name, b.name))
    bb = occ.boundingBox
    print('bbox x %.1f..%.1f y %.1f..%.1f z %.1f..%.1f' % (bb.minPoint.x * 10, bb.maxPoint.x * 10, bb.minPoint.y * 10,
                                                         bb.maxPoint.y * 10, bb.minPoint.z * 10, bb.maxPoint.z * 10))
