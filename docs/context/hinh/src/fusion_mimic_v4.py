# Fusion script (FULL ASSEMBLE): mimic arm v4 = clean, solid 1:2 version of the user's arm.
# Same joint positions and link ratios as v3 (big arm x 0.5), but every printed part is rebuilt from simple solids:
#   base   = round disc D90 + a rectangular box at -X (rocker switch on top, 1x8 female pin header in the -Z
#            side wall, hollow from below for weights + wiring, J1 pot inserted from below)
#   J1     = plain turntable (no pulley) + neck + column up to the J2 hub
#   L1, L2 = solid tapered bars (hull of the two joint circles), no slots; round bosses over each pot / shaft
#   wrist  = J4 hub + plate + J5 pot housing (offset to +Z so the wrist never meets L2), stop pin on L2 at -55 deg
#   J5     = knurled grip D18 x 30 with a pointer ridge
# Links alternate in Z (shoulder -Z, L1 +Z, L2 -Z, wrist +Z) like the big arm. Pot mount learned from v2cd:
# 3 mm plate with D7.5 bushing hole + tab slot; child has a D15 counterbore over washer 0.5 + M7 nut 2.5
# (AF 11) and a D6.05 blind bore with a 0.5 mm rib that keys into the split slot of the 15 mm shaft
# (7.5 mm engaged). Pot seat = stadium (D17.4 circle + 17.4 wide straight exit toward the terminals), no spikes.
# Anti-rotation lug at 9 o'clock (shaft toward the viewer, pins down) = -w, w = a x t.
# At mid travel the shaft slot is parallel to the lug row (confirmed by the user).
import adsk.core, adsk.fusion, math

NAME = 'Tay mimic v4 (ban 1-2)'
OLD = ('Tay mimic (nua co):1', 'Tay mimic v2 (nua co):1', 'Tay mimic (ban thu 1-2):1', NAME + ':1')
PLACE = (0.0, -8.5, 250.0)
SHAFT = 15.0                  # shaft length from the case face (15 mm version)
NUT_T, WASH_T = 2.5, 0.5      # M7 nut + washer on the bushing
STACK = NUT_T + WASH_T
CB_R = 7.5                    # child counterbore D15 (nut AF 11 -> corners D12.7, washer up to D14)
SLOT_D = 7.5                  # split slot depth from the shaft tip
RIB0 = SHAFT - SLOT_D + 1.0   # rib starts 1 mm above the slot bottom
BORE_D, RIB_T = 6.05, 0.8     # keyed bore + rib: coupon row 3 / col 3 picked as best fit
RIB_SPAN = BORE_D + 0.3
STAD_T = 18.5                 # pot seat straight exit length toward the terminals
J2, J3, J4 = 51.0, 111.0, 171.0
# joint limits (deg), 3 deg inside the big arm's measured hard stops (CAD: J2 -128/+71, J3 +-110, J4 -29/none)
LIM = {'J2': (-125, 68), 'J3': (-107, 107), 'J4': (-26, 150)}
ZG = 11.0                     # J5 axis offset (+Z) so the wrist stays on its own side of L2
tb = adsk.fusion.TemporaryBRepManager.get()
DIFF = adsk.fusion.BooleanTypes.DifferenceBooleanType
UNION = adsk.fusion.BooleanTypes.UnionBooleanType
INTER = adsk.fusion.BooleanTypes.IntersectionBooleanType

PRINT_NAME = {'De': 'De + hop cong tac (in)', 'Joint 1': 'Vai J1 (in)', 'Joint 2': 'Khau 1 (in)',
              'Joint 3': 'Khau 2 (in)', 'Joint 4': 'Co tay (in)', 'Joint 5': 'Tay cam J5 (in)',
              'Coupon': 'Mau thu lo truc (in)'}
ORDER = ['Mimic De', 'Mimic Joint 1', 'Mimic Joint 2', 'Mimic Joint 3', 'Mimic Joint 4', 'Mimic Joint 5']
Y, Z, X = (0, 1, 0), (0, 0, 1), (1, 0, 0)
# pot: (tag, holder comp, child comp, face centre, axis body->bushing, lug dir, plate thickness)
POTS = [('J1', 'De', 'Joint 1', (0, 16, 0), Y, (-1, 0, 0), 3.5),
        ('J2', 'Joint 1', 'Joint 2', (0, J2, -3.5), Z, (0, -1, 0), 3.0),
        ('J3', 'Joint 2', 'Joint 3', (0, J3, 3.5), (0, 0, -1), (0, -1, 0), 3.0),
        ('J4', 'Joint 4', 'Joint 3', (0, J4, 3.5), (0, 0, -1), (0, -1, 0), 3.0),
        ('J5', 'Joint 4', 'Joint 5', (27, J4, ZG), X, (0, 1, 0), 3.0)]
JOINTS = [('Mimic J1 (de)', 'De', 'Joint 1', 'J1'), ('Mimic J2 (vai)', 'Joint 1', 'Joint 2', 'J2'),
          ('Mimic J3 (khuyu)', 'Joint 2', 'Joint 3', 'J3'), ('Mimic J4 (co tay)', 'Joint 3', 'Joint 4', 'J4'),
          ('Mimic J5 (xoay)', 'Joint 4', 'Joint 5', 'J5')]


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


def along(face, a, s0, s1, r):
    return cyl(add(face, a, s0), add(face, a, s1), r)


def hull(c0, r0, c1, r1, z0, z1):
    """Solid hull of two circles in the XY plane (centres c0, c1 as (x, y)), extruded z0..z1."""
    dx, dy = c1[0] - c0[0], c1[1] - c0[1]
    L = math.hypot(dx, dy)
    ux, uy = dx / L, dy / L
    nx, ny = -uy, ux
    sa = (r0 - r1) / L
    ca = math.sqrt(1 - sa * sa)
    zc, h = (z0 + z1) / 2, z1 - z0
    quad = obox(((c0[0] + c1[0]) / 2, (c0[1] + c1[1]) / 2, zc), (ux, uy, 0), Z, L, h, 4 * (r0 + r1))
    for s in (1, -1):
        N = (sa * ux + s * ca * nx, sa * uy + s * ca * ny, 0)
        p = (c0[0] + r0 * N[0], c0[1] + r0 * N[1], zc)
        half = obox(add(p, N, -100), N, Z, 200, h + 2, 400)
        tb.booleanOperation(quad, half, INTER)
    return u(quad, cz(c0[0], c0[1], z0, z1, r0), cz(c1[0], c1[1], z0, z1, r1))


# WH148 B10K per datasheet: case D17 x 6.2 + rear wafer 3.0 (9.2 total), anti-rotation tab at r 7.8 at 9 o'clock
# (-w), bushing M7x0.75 x 7, shaft D6 knurled 18T, L = 15 from the case face, split slot 1 x 7.5 at the tip,
# 3 terminals 1.0 wide at 5 mm pitch reaching 12.5 + 4 = 16.5 from the axis, terminal plane 1.9 from the back.
POT_L, POT_R = 9.2, 8.5


def hexnut(face, a, t, s0, s1, af=11.0):
    w = cross(a, t)
    c = add(face, a, (s0 + s1) / 2)
    n = obox(c, t, w, af, 2 * af, s1 - s0)
    for k in (1, 2):
        g = math.radians(60 * k)
        dirn = tuple(math.cos(g) * t[i] + math.sin(g) * w[i] for i in range(3))
        tb.booleanOperation(n, obox(c, dirn, cross(a, dirn), af, 2 * af, s1 - s0), INTER)
    return d(n, along(face, a, s0 - 0.1, s1 + 0.1, 3.5))


def pot_body(face, a, t, th=3.0):
    """One body: WH148 case + wafer + tab + terminals + M7 bushing + washer + hex nut + knurled split shaft."""
    w = cross(a, t)
    b = along(face, a, -6.2, 0, POT_R)                                           # metal case
    u(b, along(face, a, -POT_L, -6.2, 8.2),                                      # rear wafer
      obox(add(add(face, a, -POT_L + 1.5), t, 9.75), t, w, 5.5, 15, 3.0),        # terminal block
      obox(add(add(face, w, -7.8), a, 0.75), w, t, 1.2, 2.0, 1.5),               # anti-rotation tab, 9 o'clock (-w)
      d(along(face, a, 0, 7, 3.5), along(face, a, -0.1, 7.1, 3.0)),              # M7 bushing
      d(along(face, a, th, th + WASH_T, CB_R - 0.6), along(face, a, th - 0.1, th + WASH_T + 0.1, 3.6)),  # washer
      hexnut(face, a, t, th + WASH_T, th + STACK),                               # M7 nut AF 11 x 2.5
      *[obox(add(add(add(face, a, -POT_L + 1.9), t, 14.5), w, 5 * k), t, w, 4, 1.0, 0.5) for k in (-1, 0, 1)])
    sh = along(face, a, 0, SHAFT, 3.0)
    for k in range(18):                                                          # 18T knurl
        g = math.radians(k * 20 + 10)
        rad = tuple(math.cos(g) * t[i] + math.sin(g) * w[i] for i in range(3))
        d(sh, obox(add(add(face, a, (7.5 + SHAFT) / 2 + 0.1), rad, 3.0), rad, cross(a, rad), 0.8, 0.7, SHAFT - 7.5))
    d(sh, obox(add(face, a, SHAFT - SLOT_D / 2 + 0.1), a, t, SLOT_D + 0.2, 1.0, 6.6))   # split slot, parallel to terminals
    return u(b, sh)


def stop_pin(jy, n_rest, lim, R, rp, rho, z0, z1):
    """Pin on the lower part that the moving link's side (outward normal n_rest at rest, hub radius R) meets
    exactly when the joint reaches lim degrees."""
    n_c = n_rest + lim
    b = math.radians(n_c - math.copysign(math.degrees(math.acos((R + rp) / rho)), lim))
    return cz(rho * math.cos(b), jy + rho * math.sin(b), z0, z1, rp)


def model():
    pr = {}
    # ---- base: disc D90 + switch box at -X, hollow from below --------------------------------------------------
    de = u(cy(0, 0, 0, 12, 45), cy(0, 0, 12, 19.5, 13), box(-78, -35, 0, 22, -21, 21))
    d(de, cy(0, 0, -0.1, 8, 37), box(-75, -36, -0.1, 19, -18, 18),           # cavity: weights + wires
      # (J1 lug exit = the stadium seat cut further down; pot goes in from below)
      box(-38, -7, 7, 11, -7, 7),                                            # J1 wire channel along the ceiling to the box
      box(-72.65, -53.35, 18.9, 22.1, -6.65, 6.65),                          # switch cut-out 19.3 x 13.3
      cy(-44, 0, 18.9, 22.1, 5),                                             # cable from the arm comes in here
      box(-75.0, -53.1, 4.5, 7.1, -21.1, -17.9),                             # 1x8 female header window (-Z side wall)
      box(38, 45.1, 11.4, 12.1, -0.6, 0.6),                                  # J1 zero mark (+X)
      *[cy(40.0 * math.cos(math.radians(a)), 40.0 * math.sin(math.radians(a)), -0.1, 1, 4.2) for a in (45, 135, 225, 315)])
    # header backstops (behind the socket ends, outside the pin row; body 8.5..9.1 assumed): one on the -X end wall,
    # one on an L post from the -Z wall; both stand on the bed (y 0) so they print without support
    u(de, box(-75.05, -74.1, 0, 7.1, -13.2, -11.6),
      box(-53.9, -51.9, 0, 7.1, -13.2, -11.6), box(-53.1, -51.9, 0, 7.1, -18.05, -11.6))
    pr['De'] = de
    # ---- shoulder: turntable + neck + column to the J2 hub (all on the -Z side above y 38) ----------------------
    sh = u(cy(0, 0, 20, 26, 16.5), cy(0, 0, 26, 37.6, 6.5), hull((0, 33), 13, (0, J2), 12.5, -12.9, -0.5))
    d(sh, box(12.5, 16.6, 25.4, 26.1, -0.6, 0.6))                                # zero mark on the turntable (+X)
    u(sh, stop_pin(J2, 180, LIM['J2'][1] - 3, 12.5, 2.5, 16, -0.6, 6))             # J2 stop, leaning back
    pr['Joint 1'] = sh
    # ---- L1: J2 -> J3, +Z side; boss around the J3 pot, cover over the J2 shaft --------------------------------
    pr['Joint 2'] = u(hull((0, J2), 12.5, (0, J3), 11, 0.3, 10), cz(0, J3, 0.3, 12.5, 11), cz(0, J2, 8, 17.5, 7),
                      cz(0, J3 - 15, -6, 0.4, 15 * math.sin(math.radians(LIM['J3'][1] - 2)) - 10.5))   # J3 stop (both ways)
    # L1 sweeps over the J1 neck when leaning forward: carve that path (neck + 0.5 mm) out of L1's hub end
    ang = 0
    while ang <= -LIM['J2'][0]:
        m = adsk.core.Matrix3D.create()
        m.setToRotation(math.radians(ang), V(0, 0, 1), P(0, J2, 0))
        e = cy(0, 0, 25, 38.1, 7.0); tb.transform(e, m)
        d(pr['Joint 2'], e)
        ang += 2
    # ---- L2: J3 -> J4, -Z side; shaft covers at both ends; stop pin for J4 pitching down ------------------------
    pr['Joint 3'] = u(hull((0, J3), 10.5, (0, J4), 10.5, -10, -0.3), cz(0, J3, -17.5, -9, 7),
                      cz(0, J4, -17.5, -9, 7), stop_pin(J4, -90, LIM['J4'][0] + 3.5, 10.5, 2.5, 15, -0.4, 6))
    # ---- wrist: J4 hub + plate + J5 housing (axis X at y J4, z ZG) ---------------------------------------------
    # J5 housing R11 + straight sides up to its top (stadium shell around the stadium seat: 1.8 walls, no knife edge)
    pr['Joint 4'] = u(hull((0, J4), 10.5, (18, J4), 10, 0.5, 12.9), cx(J4, ZG, 12, 30, 11),
                      box(12, 30, J4, J4 + 11, ZG - 11, ZG + 11))
    # ---- J5 grip: D18 x 30, knurled, pointer ridge on top ------------------------------------------------------
    gr = u(cx(J4, ZG, 30.4, 60.4, 9), box(31.5, 59.5, J4 + 8, J4 + 10, ZG - 0.9, ZG + 0.9))
    for k in range(18):
        ang = math.radians(k * 20)
        if abs(k * 20 - 90) < 15:
            continue
        n = (0, math.sin(ang), math.cos(ang))
        d(gr, obox((46.2, J4 + 9 * n[1], ZG + 9 * n[2]), X, (0, -n[2], n[1]), 24.4, 1.2, 1.4))   # x 34..58.4 (clear of the D15 cbore)
    pr['Joint 5'] = gr
    # ---- pot seats in the holder, keyed hubs in the child -------------------------------------------------------
    pots = {}
    for tag, holder, child, face, a, t, th in POTS:
        w = cross(a, t)
        s0 = -13 if tag == 'J5' else -30                                         # J5: stop at x 14, keep the J4 hub
        rs = 9.2 if tag == 'J5' else 8.7                                         # J5 seat D18.4 (PETG fit)
        lug_a = (-30, -5) if tag == 'J1' else (s0, 0.0)
        d(pr[holder],
          along(face, a, s0, 0.0, rs),                                           # pot body seat D17.4, open behind
          obox(add(add(face, t, STAD_T / 2), a, sum(lug_a) / 2), t, w, STAD_T, 2 * rs, lug_a[1] - lug_a[0]),  # stadium exit
          along(face, a, -0.1, th + 0.1, 3.75),                                  # bushing hole
          along(face, a, th, th + STACK + 0.3, CB_R))                            # room for washer + M7 nut
        if tag != 'J5':                                                          # (J5's tab groove is cut below)
            d(pr[holder], obox(add(add(face, w, -7.8), a, th / 2), w, t, 2.2, 3.0, th + 0.4))  # tab slot, 9 o'clock
        d(pr[child], along(face, a, th + 0.4, th + STACK + 0.5, CB_R),           # counterbore D15 over washer + nut
          along(face, a, th + STACK + 0.4, 7.6, 3.8),                            # relief over the bushing tip
          along(face, a, 7.5, SHAFT + 0.6, BORE_D / 2))                          # keyed bore (blind)
        u(pr[child], obox(add(face, a, (RIB0 + SHAFT + 0.6) / 2), a, t, SHAFT + 0.6 - RIB0, RIB_T, RIB_SPAN))   # rib
        pots[tag] = (holder, pot_body(face, a, t, th))
    # J5 pot drops into the housing from the top (+Y), lugs up; the 9 o'clock tab (-Z) slides down a blind groove
    d(pr['Joint 4'], box(26.9, 30.1, J4, J4 + 15, ZG - 3.9, ZG + 3.9),
      box(27.0, 28.7, J4 - 1.5, J4 + 15, ZG - 9.2, ZG - 6.7),
      box(11, 31, J4 - 12, J4 + 12, -1, 0.5))                                    # flat bottom at z 0.5 (J4 washer face)
    # no knife edges where the 17.4 band leaves a round shell: trim flat from t0 = sqrt(R^2 - 9.9^2)
    d(pr['Joint 2'], box(-12, 12, J3 - 12, J3 - math.sqrt(11 ** 2 - 9.9 ** 2), 10, 12.6))          # J3 boss above the bar
    d(pr['Joint 4'], box(-11.5, -8.7, J4 - 11, J4 - math.sqrt(10.5 ** 2 - 9.9 ** 2), 3.5, 13))     # J4 hub, -X arc
    # wire room: 3 mm around the lugs, cut from the holder and from everything the lugs sweep past in the joint's range
    for tag, holder, other, jy, lo, hi in (('J2', 'Joint 1', 'Joint 2', J2, -LIM['J2'][1], -LIM['J2'][0]),
                                           ('J3', 'Joint 2', 'Joint 3', J3, -LIM['J3'][1], -LIM['J3'][0]),
                                           ('J4', 'Joint 4', 'Joint 3', J4, LIM['J4'][0], LIM['J4'][1])):
        face, a, t = [(p[3], p[4], p[5]) for p in POTS if p[0] == tag][0]
        env = lambda: obox(add(add(face, t, 13), a, -6.5), t, cross(a, t), 14, 17.4, 7)
        d(pr[holder], env())
        ang = lo
        while ang <= hi:
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.radians(ang), V(0, 0, 1), P(0, jy, 0))
            e = env(); tb.transform(e, m)
            if e.boundingBox.intersects(pr[other].boundingBox):
                d(pr[other], e)
            ang += 3
    # header 21.2 x 2.0 x 12 (incl. pins), socket face 0.7 proud of the wall so its pins end 3 mm from the switch
    # (socket body 8.5 = z -21.7..-13.2, 8 tails at 2.54 pitch x -72.9..-55.1 reach z -9.7)
    ghosts = {'De': [('Header cai 1x8 (uom)', u(box(-74.6, -53.4, 4.8, 6.8, -21.7, -13.2),
                                                box(-73.3, -54.7, 5.5, 6.1, -13.3, -9.7)))]}
    # ---- test coupon (compact): 4x4 grid at 11 mm pitch on a 44 x 45 x 1.2 plate, bosses D9.5 x 6 tall
    # columns = bore D6.25/6.15/6.05/5.95 (k+1 notches on the -Z edge), rows = rib 0.5/0.7/0.8/0.9 (r+1 notches on
    # the -X edge); bore 5.1 deep over a 1 mm floor, rib on the tip end (1.1 mm lead-in at the mouth); print plate-down
    cp = box(52.5, 96.5, 0, 1.2, -6, 39)
    for row, (zr, rt) in enumerate(((0, 0.5), (11, 0.7), (22, 0.8), (33, 0.9))):
        for k, (xk, dk) in enumerate(((58, 6.25), (69, 6.15), (80, 6.05), (91, 5.95))):
            u(cp, cy(xk, zr, 0, 6, 4.75))
            d(cp, cy(xk, zr, 1, 6.1, dk / 2))
            u(cp, box(xk - (dk + 0.3) / 2, xk + (dk + 0.3) / 2, 1, 5, zr - rt / 2, zr + rt / 2))
        d(cp, *[box(52.4, 53.9, -0.1, 1.3, zr - 3 + 1.6 * j, zr - 2.2 + 1.6 * j) for j in range(row + 1)])
    for k, xk in enumerate((58, 69, 80, 91)):
        d(cp, *[box(xk - 3 + 1.6 * j, xk - 2.2 + 1.6 * j, -0.1, 1.3, -6.1, -4.6) for j in range(k + 1)])
    pr['Coupon'] = cp
    return pr, pots, ghosts


# ---------------------------------------------------------------- fillets ------------------------------------------
def _in_seat(cname, p):
    """True if point p (cm, component space) lies on a pot seat of this holder (circle + stadium band, case-face
    plane included): a fillet there would grow into the pot. Same for the header window + backstops in the base."""
    if cname == 'De' and -76 <= p.x * 10 <= -52 and p.y * 10 <= 8 and p.z * 10 <= -10:
        return True
    for tag, holder, child, face, a, t, th in POTS:
        if holder != cname:
            continue
        w = cross(a, t)
        q = (p.x * 10 - face[0], p.y * 10 - face[1], p.z * 10 - face[2])
        s, tt, ww = (sum(q[i] * v[i] for i in range(3)) for v in (a, t, w))
        rs = 9.2 if tag == 'J5' else 8.7
        s_hi = 2.2 if tag == 'J5' else 0.3                                       # J5: + its tab groove
        if (-14 if tag == 'J5' else -31) <= s <= s_hi and (math.hypot(tt, ww) <= rs + 0.6 or (0 <= tt <= STAD_T + 0.6 and abs(ww) <= rs + 0.6)):
            return True
    return False


def _candidates(b, tried, cname=None):
    out = []
    for e in b.edges:
        if e.length < 0.25 or e.faces.count != 2:
            continue
        bad = False
        for f in e.faces:
            g = f.geometry
            if isinstance(g, (adsk.core.Torus, adsk.core.NurbsSurface)):
                bad = True
            if isinstance(g, adsk.core.Cylinder) and (g.radius < 0.76 or 0.85 < g.radius < 0.95):   # holes, pot seats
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
        if cname and _in_seat(cname, p):
            tried.add(key)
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


def soften(comp, name, r=0.15, chunk=8):
    """Round the edges of one printed body in small groups; a failing group is retried edge by edge (r, r/2)."""
    fil = comp.features.filletFeatures
    tried, good, bad = set(), 0, 0
    for _ in range(400):
        cands = _candidates(comp.bRepBodies.itemByName(name), tried, comp.name.replace('Mimic ', ''))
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
    return '%s: %d edges rounded, %d skipped' % (name, good, bad)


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
    pr, pots, ghosts = model()
    m = adsk.core.Matrix3D.create()
    m.translation = V(PLACE[0] / 10, PLACE[1] / 10, PLACE[2] / 10)
    top = root.occurrences.addNewComponent(m)
    top.component.name = NAME
    occs, log = {}, []
    for cname in PRINT_NAME:
        o = top.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
        o.component.name = 'Mimic ' + cname
        bf = o.component.features.baseFeatures.add()
        bf.startEdit()
        o.component.bRepBodies.add(pr[cname], bf).name = PRINT_NAME[cname]
        for tag, (holder, pb) in pots.items():
            if holder == cname:
                o.component.bRepBodies.add(pb, bf).name = 'Chiet ap %s WH148 B10K' % tag
        for gn, gb in ghosts.get(cname, []):
            o.component.bRepBodies.add(gb, bf).name = gn
        bf.finishEdit()
        if fillet and cname not in ('Joint 5', 'Coupon'):
            log.append(soften(o.component, PRINT_NAME[cname]))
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
    print(*log, sep='\n')


# ---------------------------------------------------------------- read-only checks ---------------------------------
def _comps():
    des = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
    top = des.rootComponent.occurrences.itemByName(NAME + ':1')
    return des, top, {o.component.name: list(o.bRepBodies) for o in top.childOccurrences}


class _Tmp:
    def __init__(self, body, name):
        self.b, self.name = body, name


def _hit(movers, statics, m):
    vol, names = 0.0, set()
    for b in movers:
        t1 = tb.copy(b.b if isinstance(b, _Tmp) else b)
        if m is not None:
            tb.transform(t1, m)
        for c in statics:
            cs = c.b if isinstance(c, _Tmp) else c
            if not t1.boundingBox.intersects(cs.boundingBox):
                continue
            t2 = tb.copy(t1)
            tb.booleanOperation(t2, tb.copy(cs), INTER)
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
    for x in ORDER:
        pots = [b for b in comps[x] if b.name.startswith('Chiet ap ')]
        v, n = _hit(pots, [b for b in comps[x] if b.name.endswith('(in)')], None)
        if n:
            hits.append('own %.1f mm3 %s' % (v, sorted(n)))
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
    print('HITS' if hits else 'NO INTERFERENCE', *hits, sep='\n  ')


def _strip(potb, tag, shaft=True, nut=False):
    """Temp copy of a pot body without its shaft (it turns with the hub) and/or without its nut."""
    face, a, th = [(p[3], p[4], p[6]) for p in POTS if p[0] == tag][0]
    fw = tuple(face[i] + PLACE[i] for i in range(3))
    t = tb.copy(potb)
    if shaft:
        d(t, along(fw, a, th + 0.05, SHAFT + 1, 3.3))
    if nut:
        d(t, along(fw, a, th - 0.05, th + STACK + 0.1, CB_R))
    return t


def _stripped(comps, names):
    out = []
    for n in names:
        for b in comps[n]:
            out.append(_Tmp(_strip(b, b.name.split()[2]), b.name) if b.name.startswith('Chiet ap ') else b)
    return out


def sweep(angles=(-90, -60, -50, -30, 30, 60, 90, 120)):
    """Rotate temp copies of everything above a pitch joint against everything below (shafts left out)."""
    des, top, comps = _comps()
    for k, jy in ((2, J2), (3, J3), (4, J4)):
        lower = _stripped(comps, ORDER[:k])
        upper = _stripped(comps, ORDER[k:])
        res = []
        for ang in angles:
            m = adsk.core.Matrix3D.create()
            m.setToRotation(math.radians(ang), V(0, 0, 1), P(PLACE[0], PLACE[1] + jy, PLACE[2]))
            v, n = _hit(upper, lower, m)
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
            v, n = _hit(hub_b, host + [potb], m)
            res.append('%d:%s' % (s, 'ok' if not n else '%.0f %s' % (v, sorted(n)[:1])))
        od = out_dir.get(tag, tuple(-x for x in a))
        pn = _Tmp(_strip(potb, tag, shaft=False, nut=True), potb.name)
        res2 = []
        for s in (3, 8, 15, 25):
            m = adsk.core.Matrix3D.create(); m.translation = V(od[0] * s / 10, od[1] * s / 10, od[2] * s / 10)
            v, n = _hit([pn], host, m)
            res2.append('%d:%s' % (s, 'ok' if not n else '%.0f %s' % (v, sorted(n)[:1])))
        print('%s: hub off %s | pot out %s' % (tag, ' '.join(res), ' '.join(res2)))


def limits(step=1, span=150):
    """First contact angle of each pitch joint in both directions (shafts left out), 1 deg steps."""
    des, top, comps = _comps()
    for k, jy in ((2, J2), (3, J3), (4, J4)):
        lower = _stripped(comps, ORDER[:k])
        upper = _stripped(comps, ORDER[k:])
        out = []
        for sgn in (-1, 1):
            hit_at = None
            for i in range(1, span + 1):
                m = adsk.core.Matrix3D.create()
                m.setToRotation(math.radians(sgn * i * step), V(0, 0, 1), P(PLACE[0], PLACE[1] + jy, PLACE[2]))
                v, n = _hit(upper, lower, m)
                if v > 0.5:
                    hit_at = (sgn * i * step, sorted(n)[:2])
                    break
            out.append(str(hit_at))
        print('J%d' % k, ' | '.join(out))