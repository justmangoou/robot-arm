# Real Fusion fillets on a body built by script, plus the self-review tools (screenshots, 30 deg overhang check, STL).
# Exec after a gripper script (needs P, V, tb, _add, _new_comp, _y_up, overhangs, star_doc). Model frame is Z-up, mm.
import math, os, struct, tempfile
from collections import Counter
SHOTS = tempfile.gettempdir().replace('\\', '/') + '/'
OVERHANG = 30.0                 # owner's slicer (Bambu) support threshold angle, measured from the horizontal


class Part:
    """First body of a component, addressed in model coordinates."""
    def __init__(self, comp, d, name, body, dx, dy, dz):
        self.comp, self.d, self.off = comp, d, (dx, dy, dz)
        _add(comp, d, [(name, _y_up(body, dx, dy, dz))])
        self.fails = []

    @property
    def body(self):
        return self.comp.bRepBodies.item(0)

    def mm(self, p):
        dx, dy, dz = self.off
        return p.x * 10 - dx, -(p.z * 10 - dz), p.y * 10 - dy

    def edges(self, pred):
        out = adsk.core.ObjectCollection.create()
        for e in self.body.edges:
            ev = e.evaluator
            _, t0, t1 = ev.getParameterExtents()
            pts = [self.mm(ev.getPointAtParameter(t0 + (t1 - t0) * f)[1]) for f in (0.001, 0.25, 0.5, 0.75, 0.999)]
            if pred(pts):
                out.add(e)
        return out

    def fillet(self, tag, pred, r, chain=True):
        es = self.edges(pred)
        if not es.count:
            self.fails.append(tag + ': no edges')
            return
        ff = self.comp.features.filletFeatures
        inp = ff.createInput()
        inp.isRollingBallCorner = True
        inp.edgeSetInputs.addConstantRadiusEdgeSet(es, adsk.core.ValueInput.createByReal(r / 10), chain)
        try:
            f = ff.add(inp)
            f.name = tag
            print('fillet', tag, 'R', r, 'edges', es.count, 'health', f.healthState)
        except RuntimeError as x:
            self.fails.append('%s R%s (%d edges): %s' % (tag, r, es.count, str(x).split('\n')[0][:120]))

    def model_copy(self):
        b = tb.copy(self.body)
        m = adsk.core.Matrix3D.create()
        m.setToRotation(-math.pi / 2, V(1, 0, 0), P(0, 0, 0))
        m.translation = V(*[c / 10 for c in self.off])
        m.invert()
        tb.transform(b, m)
        return b


def support_report(b, bed_z):
    agg = {}
    for z0, z1, a, m, k in overhangs(b, 1, bed_z, OVERHANG):
        key = (round(z0, 1), round(z1, 1))
        agg[key] = round(agg.get(key, 0) + m, 1)
    print('needs support at %.0f deg {(z range): mm2}:' % OVERHANG, {k: v for k, v in agg.items() if v >= 2})


def export_part(part, bed_z, path):
    b = part.model_copy()
    m = adsk.core.Matrix3D.create()
    m.translation = V(0, 0, -bed_z / 10)
    tb.transform(b, m)
    comp = _new_comp(part.d.rootComponent, 'tam - xuat stl')
    _add(comp.component, part.d, [('stl', b)])
    os.makedirs(os.path.dirname(path), exist_ok=True)
    o = part.d.exportManager.createSTLExportOptions(comp.component.bRepBodies.item(0), path)
    o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
    o.isBinaryFormat = True
    ok = part.d.exportManager.execute(o)
    comp.deleteMe()
    data = open(path, 'rb').read()
    n = struct.unpack('<I', data[80:84])[0]
    e, zz = Counter(), []
    for i in range(n):
        v = struct.unpack('<9f', data[84 + 50 * i + 12:84 + 50 * i + 48])
        t = [tuple(round(c, 4) for c in v[j:j + 3]) for j in (0, 3, 6)]
        zz += [q[2] for q in t]
        for a, c in ((0, 1), (1, 2), (2, 0)):
            e[(t[a], t[c])] += 1
    print('export', ok, 'tris', n, 'open edges', sum(1 for k, c in e.items() if e[(k[1], k[0])] != c), 'z', min(zz), max(zz))


def shots(part, prefix, views, target, extents):
    """views: {name: (x, y, z) direction in model frame}; target: model point (mm)."""
    app = adsk.core.Application.get()
    vp = app.activeViewport
    keep = vp.camera
    hidden = [o for o in part.d.rootComponent.occurrences if o.component != part.comp and o.isLightBulbOn]
    for o in hidden:
        o.isLightBulbOn = False
    dx, dy, dz = part.off
    w = lambda x, y, z: ((x + dx) / 10, (z + dy) / 10, (-y + dz) / 10)
    first = next(iter(views))
    for name, v in [(first, views[first])] + list(views.items()):      # the first grab after a camera jump can be blank
        cam = vp.camera
        cam.isSmoothTransition = False
        cam.cameraType = adsk.core.CameraTypes.OrthographicCameraType
        t = w(*target)
        s = w(target[0] + v[0] * 200, target[1] + v[1] * 200, target[2] + v[2] * 200)
        cam.target, cam.eye, cam.upVector = adsk.core.Point3D.create(*t), adsk.core.Point3D.create(*s), V(0, 1, 0)
        cam.viewExtents = extents
        vp.camera = cam
        vp.refresh()
        adsk.doEvents()
        vp.saveAsImageFile(SHOTS + prefix + name + '.png', 800, 800)
    for o in hidden:
        o.isLightBulbOn = True
    keep.isSmoothTransition = False
    vp.camera = keep
