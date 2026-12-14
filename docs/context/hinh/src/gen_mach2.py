# Generates the board-2 (2 x ADS1115 on a 5x7 cm perfboard, 24 x 18 holes) drawings:
#   05_so_do_gop_mach2_5x7.svg : the user's combined diagram with the left panel replaced
#   06_mach2_mat_sau.svg       : solder side (mirrored left <-> right), for soldering
# Coordinates (c, r) are TOP-VIEW hole indices: c = 0..23 left -> right, r = 0..17 top -> bottom.
import os

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.dirname(HERE)

# ---------------- netlist on the board (top-view hole coordinates) ----------------
ADS1_PINS = {c: n for c, n in zip(range(1, 11), ["VDD", "GND", "SCL", "SDA", "ADDR", "ALRT", "A0", "A1", "A2", "A3"])}
ADS2_PINS = {c: n for c, n in zip(range(13, 23), ["VDD", "GND", "SCL", "SDA", "ADDR", "ALRT", "A0", "A1", "A2", "A3"])}
PIN_ROW = 6
HDR4 = {1: "3V3", 2: "GND", 3: "SCL", 4: "SDA"}            # row 17 -> board 1
JST8 = {7: "J4", 8: "J3", 9: "J2", 10: "J1", 11: "GND", 12: "3V3", 13: "SW", 14: "J5"}  # row 17 -> master
JST_NO = {c: i + 1 for i, c in enumerate(range(7, 15))}
CONN_ROW = 17

# bare tinned-copper runs (solder bridges), net name for colour/labels
BARE = [
    ("3V3", (1, 6), (1, 17)), ("GND", (2, 6), (2, 17)), ("SCL", (3, 6), (3, 17)), ("SDA", (4, 6), (4, 17)),
    ("GND", (5, 6), (5, 11)), ("GND", (5, 10), (11, 10)), ("GND", (11, 9), (11, 17)),
    ("J4", (7, 6), (7, 8)), ("J3", (8, 6), (8, 8)), ("J2", (9, 6), (9, 8)), ("J1", (10, 6), (10, 8)),
    ("3V3", (13, 6), (13, 8)), ("3V3", (13, 8), (12, 8)), ("3V3", (12, 8), (12, 17)),
    ("GND", (14, 6), (14, 9)), ("SCL", (15, 6), (15, 13)), ("SDA", (16, 6), (16, 14)),
    ("3V3", (17, 6), (17, 8)), ("3V3", (20, 6), (20, 8)),
    ("SW", (21, 6), (21, 15)), ("SW", (21, 15), (13, 15)), ("SW", (13, 15), (13, 17)),
    ("J5", (22, 6), (22, 16)), ("J5", (22, 16), (14, 16)), ("J5", (14, 16), (14, 17)),
    ("GND", (23, 9), (23, 12)),
]
# insulated wires: soldered only at both ends (they may cross bare runs)
WIRES = [
    ("GND", [(5, 11), (2, 11)]),
    ("3V3", [(1, 12), (12, 12)]),
    ("SCL", [(15, 13), (3, 13)]),
    ("SDA", [(16, 14), (4, 14)]),
    ("GND", [(14, 9), (11, 9)]),
    ("GND", [(23, 9), (14, 9)]),
    ("3V3", [(17, 7), (13, 7)]),
    ("3V3*", [(20, 8), (17, 8)]),
    ("J4", [(7, 7), (7, 17)]), ("J3", [(8, 7), (8, 17)]), ("J2", [(9, 7), (9, 17)]), ("J1", [(10, 7), (10, 17)]),
]
CAPS = [((7, 8), (7, 10)), ((8, 8), (8, 10)), ((9, 8), (9, 10)), ((10, 8), (10, 10)), ((22, 12), (23, 12))]

COL = {"3V3": "#8e44ad", "3V3*": "#b388d9", "GND": "#1b1b1b", "SCL": "#e08a00", "SDA": "#1565c0",
       "J1": "#c62828", "J2": "#ef6c00", "J3": "#2e7d32", "J4": "#00897b", "J5": "#6a1b9a", "SW": "#d81b60"}


def esc(s):
    return s.replace("&", "&amp;").replace("<", "&lt;")


def tag(x, y, text, color, size=13, anchor="middle", fg="#fff"):
    w = 7.2 * len(text) * size / 13 + 8
    x0 = x - w / 2 if anchor == "middle" else (x if anchor == "start" else x - w)
    return (f'<rect x="{x0:.1f}" y="{y - size:.1f}" width="{w:.1f}" height="{size + 6}" rx="2" fill="{color}"/>'
            f'<text x="{x0 + w / 2:.1f}" y="{y + 1:.1f}" text-anchor="middle" font-size="{size}" font-weight="700" fill="{fg}">{esc(text)}</text>')


# ---------------- shared board renderer ----------------
def board(hx, hy, p, mirror, show_back):
    """hx(c), hy(r) give pixel centres; returns svg string of the board itself."""
    s = []
    xs = [hx(0), hx(23)]
    x0, x1 = min(xs) - 1.6 * p, max(xs) + 1.6 * p
    y0, y1 = hy(0) - 1.7 * p, hy(17) + 1.7 * p
    s.append(f'<rect x="{x0:.1f}" y="{y0:.1f}" width="{x1 - x0:.1f}" height="{y1 - y0:.1f}" rx="{p * 0.6:.1f}" fill="#2e8b57" stroke="#1d5e3a" stroke-width="3"/>')
    for cx, cy in ((x0 + 0.75 * p, y0 + 0.75 * p), (x1 - 0.75 * p, y0 + 0.75 * p), (x0 + 0.75 * p, y1 - 0.75 * p), (x1 - 0.75 * p, y1 - 0.75 * p)):
        s.append(f'<circle cx="{cx:.1f}" cy="{cy:.1f}" r="{p * 0.33:.1f}" fill="#fff"/>')
    for c in range(24):
        for r in range(18):
            s.append(f'<circle cx="{hx(c):.1f}" cy="{hy(r):.1f}" r="{p * 0.3:.1f}" fill="#c9a04a"/><circle cx="{hx(c):.1f}" cy="{hy(r):.1f}" r="{p * 0.12:.1f}" fill="#3b2f1a"/>')
    return "\n".join(s), (x0, y0, x1, y1)


# =====================================================================================
# 05: combined diagram, left panel replaced (top view)
# =====================================================================================
def make_combined():
    p = 21.0
    bx, by = 128.0, 182.0
    hx = lambda c: bx + c * p
    hy = lambda r: by + r * p
    s = ['<svg xmlns="http://www.w3.org/2000/svg" xmlns:xlink="http://www.w3.org/1999/xlink" viewBox="0 0 2000 1880" '
         'font-family="Segoe UI, Arial, sans-serif">',
         '<image href="src/so_do_gop_cu.webp" x="0" y="0" width="2000" height="1880"/>',
         # erase the whole old left panel, frame included (all boards are in the same box anyway)
         '<rect x="12" y="78" width="800" height="786" fill="#fff"/>',
         # right edge of the old frame (x=815): erase except where the 4 wires cross it
         ''.join(f'<rect x="811" y="{a}" width="8" height="{b - a}" fill="#fff"/>' for a, b in
                 ((80, 683), (691, 708), (716, 732), (740, 757), (765, 860))),
         '<rect x="756" y="80" width="62" height="12" fill="#fff"/><rect x="756" y="846" width="62" height="16" fill="#fff"/>',
         # old 4-pin intermediate header of board 1 + its labels: removed (wires go straight to the ESP32)
         '<rect x="728" y="668" width="62" height="108" fill="#fff"/>',
         '<rect x="770" y="784" width="96" height="24" fill="#fff"/>',
         '<text x="30" y="112" font-size="17" font-weight="700" fill="#1f3a5a">MẠCH 2 · board 5×7 cm (24×18 lỗ, cắt 1,2 mm mép cột 23) · mặt trên · 2 × ADS1115</text>',
         '<text x="30" y="134" font-size="13" fill="#333">ADS cắm trên header cái 10 chân · dây nối ở MẶT SAU: xem hình 06_mach2_mat_sau.png</text>']
    b, (X0, Y0, X1, Y1) = board(hx, hy, p, False, False)
    s.append(b)
    # female headers under the modules
    for c0 in (1, 13):
        s.append(f'<rect x="{hx(c0) - 0.5 * p:.1f}" y="{hy(PIN_ROW) - 0.45 * p:.1f}" width="{10 * p:.1f}" height="{0.9 * p:.1f}" fill="#111"/>')
    # ADS photos: pad VDD centre in photo = (57, 322), pitch 49 px
    sc = p / 49.0
    for c0, name, addr in ((1, "ADS1115 #1", "0x48 · ADDR→GND"), (13, "ADS1115 #2", "0x49 · ADDR→3V3")):
        ix, iy = hx(c0) - 57 * sc, hy(PIN_ROW) - 322 * sc
        s.append(f'<image href="src/ads1115.png" x="{ix:.1f}" y="{iy:.1f}" width="{547 * sc:.1f}" height="{365 * sc:.1f}" preserveAspectRatio="none"/>')
        s.append(tag(ix + 547 * sc / 2, iy - 6, f"{name} · {addr}", "#0e2e55", 12))
    # caps
    for (a, bb) in CAPS:
        xa, ya, xb, yb = hx(a[0]), hy(a[1]), hx(bb[0]), hy(bb[1])
        cx, cy = (xa + xb) / 2, (ya + yb) / 2
        s.append(f'<line x1="{xa}" y1="{ya}" x2="{xb}" y2="{yb}" stroke="#ddd" stroke-width="2"/>')
        s.append(f'<ellipse cx="{cx}" cy="{cy}" rx="{p * 0.42 if xa == xb else p * 0.55}" ry="{p * 0.55 if xa == xb else p * 0.42}" fill="#f0a830" stroke="#8a5a00"/>')
    s.append(f'<text x="{hx(5.7):.1f}" y="{hy(9.25):.1f}" font-size="11" fill="#fff" text-anchor="end">4 tụ 104</text>')
    s.append(f'<text x="{hx(22.5):.1f}" y="{hy(13.2):.1f}" font-size="11" fill="#fff" text-anchor="middle">tụ J5</text>')
    # 4-pin male header -> board 1, JST 8P -> master
    s.append(f'<rect x="{hx(1) - 0.5 * p:.1f}" y="{hy(17) - 0.5 * p:.1f}" width="{4 * p:.1f}" height="{p:.1f}" fill="#111"/>')
    s.append(f'<rect x="{hx(7) - 0.6 * p:.1f}" y="{hy(17) - 0.6 * p:.1f}" width="{8.2 * p:.1f}" height="{1.2 * p:.1f}" fill="#f5f0e1" stroke="#555"/>')
    for c in list(HDR4) + list(JST8):
        s.append(f'<rect x="{hx(c) - 3}" y="{hy(17) - 3}" width="6" height="6" fill="#d4a017"/>')
    for c, n in JST8.items():
        s.append(f'<text x="{hx(c)}" y="{hy(17) + 1.3 * p:.1f}" font-size="8" text-anchor="middle" fill="#fff">{n}</text>')
    s.append(f'<text x="{hx(2.5):.1f}" y="{hy(17) + 1.3 * p:.1f}" font-size="8" text-anchor="middle" fill="#fff">3V3 GND SCL SDA</text>')
    s.append(f'<text x="{hx(0.4):.1f}" y="{Y1 + 16:.1f}" font-size="12" text-anchor="end" fill="#1f3a5a" font-weight="700">4P → ESP32</text>')
    # 4 wires straight from the 4P header to the ESP32 pins (they join the existing jumpers of board 1)
    tgt = {1: ("3V3", 736, 611, 748), 2: ("GND", 761, 604, 754), 3: ("SCL", 712, 597, 760), 4: ("SDA", 687, 590, 766)}
    for c, (n, ty, yh, xd) in tgt.items():
        path = f"M{hx(c)} {hy(17)} V{yh} H{xd} V{ty} H822"
        s.append(f'<path d="{path}" stroke="#fff" stroke-width="7" fill="none"/><path d="{path}" stroke="{COL[n]}" stroke-width="3.5" fill="none"/>')
    s.append('<text x="770" y="579" font-size="11" font-weight="700" fill="#1f3a5a" text-anchor="end">4 dây nối thẳng → chân ESP32: SDA→G6 · SCL→G7 · 3V3 · GND (bỏ header trung gian)</text>')
    # 8-wire cable down to the master
    cx0, cx1 = hx(7), hx(14)
    cxm = (cx0 + cx1) / 2
    s.append(f'<path d="M{cxm:.1f} {Y1 + 22:.1f} V{640}" stroke="#444" stroke-width="12" fill="none"/>')
    s.append(f'<text x="{cxm + 12:.1f}" y="626" font-size="11" fill="#333">JST-XH 8P · cáp 8 sợi ≤ 50 cm ra khỏi hộp → tay master</text>')
    # master: 5 real WH148 pots seen from the back + the toggle switch
    s.append('<rect x="22" y="642" width="720" height="214" rx="10" fill="#fafafa" stroke="#90a4ae" stroke-width="1.5" stroke-dasharray="6 4"/>')
    s.append('<text x="34" y="662" font-size="13" font-weight="700" fill="#1f3a5a">TAY MASTER (nửa cỡ) · 5 chiết áp WH148 B10K trục 20 mm (nhìn MẶT SAU, chân quay xuống) + công tắc gạt</text>')
    sc = 0.19
    # pot photo crop in chiet_ap_mat_sau.webp: x 80..460, y 200..750; pin tips (left, mid, right)
    tips = ((265, 740), (352, 707), (440, 672))
    BUS3, BUSG = 798, 810
    pots = [("J1 đế", "J1"), ("J2 vai", "J2"), ("J3 khuỷu", "J3"), ("J4 cổ tay", "J4"), ("J5 xoay", "J5")]
    jno = {n: JST_NO[c] for c, n in JST8.items()}
    for i, (lbl, n) in enumerate(pots):
        x0, y0 = 40 + i * 118, 686
        s.append(f'<svg x="{x0}" y="{y0}" width="{380 * sc:.1f}" height="{550 * sc:.1f}" viewBox="80 200 380 550">'
                 f'<image href="src/chiet_ap_mat_sau.webp" x="0" y="0" width="1024" height="1024"/></svg>')
        s.append(f'<text x="{x0 + 36}" y="{y0 - 6}" font-size="13" font-weight="700" text-anchor="middle" fill="{COL[n]}">{lbl}</text>')
        (lx, ly), (mx, my), (rx, ry) = [(x0 + (tx - 80) * sc, y0 + (ty - 200) * sc) for tx, ty in tips]
        # left pin = chân 3 -> 3V3, right pin = chân 1 -> GND, middle = chân 2 -> Jx
        s.append(f'<path d="M{lx:.1f} {ly:.1f} V{BUS3}" stroke="{COL["3V3"]}" stroke-width="2.5" fill="none"/><circle cx="{lx:.1f}" cy="{BUS3}" r="3" fill="{COL["3V3"]}"/>')
        s.append(f'<path d="M{rx:.1f} {ry:.1f} V{BUSG}" stroke="{COL["GND"]}" stroke-width="2.5" fill="none"/><circle cx="{rx:.1f}" cy="{BUSG}" r="3" fill="{COL["GND"]}"/>')
        s.append(f'<path d="M{mx:.1f} {my:.1f} V{y0 + 140}" stroke="{COL[n]}" stroke-width="2.5" fill="none"/>')
        s.append(tag(mx, y0 + 148, f"{n} → JST {jno[n]}", COL[n], 10))
        s.append(f'<text x="{lx - 3:.1f}" y="{ly + 2:.1f}" font-size="9" text-anchor="end" fill="#555">3</text>'
                 f'<text x="{rx + 4:.1f}" y="{ry + 2:.1f}" font-size="9" fill="#555">1</text>')
    # switch
    sx = 640
    s.append(f'<rect x="{sx - 24}" y="690" width="48" height="34" rx="5" fill="#eceff1" stroke="#455a64" stroke-width="2"/>'
             f'<line x1="{sx}" y1="707" x2="{sx + 14}" y2="694" stroke="#455a64" stroke-width="4" stroke-linecap="round"/>')
    for k, (dx, net) in enumerate(((-14, "3V3"), (0, "SW"), (14, "GND"))):
        s.append(f'<circle cx="{sx + dx}" cy="732" r="3.5" fill="#b0b0b0" stroke="#555"/>')
    s.append(f'<path d="M{sx - 14} 735 V{BUS3}" stroke="{COL["3V3"]}" stroke-width="2.5" fill="none"/>')
    s.append(f'<path d="M{sx + 14} 735 V{BUSG}" stroke="{COL["GND"]}" stroke-width="2.5" fill="none"/>')
    s.append(f'<path d="M{sx} 735 V826" stroke="{COL["SW"]}" stroke-width="2.5" fill="none"/>')
    s.append(tag(sx, 834, f"SW → JST {jno['SW']}", COL["SW"], 10))
    s.append(f'<text x="{sx}" y="684" font-size="12" text-anchor="middle" font-weight="700" fill="#d81b60">SW gạt ON–ON</text>')
    s.append(f'<text x="{sx + 30}" y="716" font-size="9" fill="#333">về 3V3 = HÚT</text>')
    # buses
    s.append(f'<path d="M40 {BUS3} H{sx - 14}" stroke="{COL["3V3"]}" stroke-width="3" fill="none"/>')
    s.append(f'<path d="M40 {BUSG} H{sx + 14}" stroke="{COL["GND"]}" stroke-width="3" fill="none"/>')
    s.append(tag(sx + 40, BUS3 + 4, f"3V3 → JST {jno['3V3']}", COL["3V3"], 10, anchor="start"))
    s.append(tag(sx + 40, BUSG + 9, f"GND → JST {jno['GND']}", COL["GND"], 10, anchor="start"))
    s.append('<text x="34" y="850" font-size="10" fill="#333">Nhìn mặt sau (lưng vỏ kim loại, chân xuống): chân TRÁI = 3 → 3V3 · GIỮA = 2 → Jx · PHẢI = 1 → GND. '
             'Đảo 1↔3 chỉ làm đảo chiều quay: app hiệu chuẩn 2 điểm tự sửa.</text>')
    # ---- fix the valve: it shares the pump MOSFET ----
    s.append('<rect x="700" y="1428" width="132" height="24" fill="#fff"/>')
    s.append(tag(702, 1446, "→ OUT− HW-517 (chung với bơm)", "#111", 11, anchor="start"))
    s.append('<rect x="1490" y="1672" width="300" height="58" fill="#f7f9fb"/>')
    s.append('<text x="1500" y="1690" font-size="11" font-weight="700" fill="#2e7d32">✔ Van mắc SONG SONG với bơm trên OUT+ / OUT−</text>')
    s.append('<text x="1500" y="1708" font-size="11" fill="#2e7d32">của 1 HW-517 (G5): HIGH = hút, LOW = nhả (đã chạy tốt).</text>')
    s.append('<text x="1500" y="1724" font-size="11" fill="#2e7d32">Không có MOSFET thứ 2.</text>')
    s.append('</svg>')
    open(os.path.join(OUT, "05_so_do_gop_mach2_5x7.svg"), "w", encoding="utf-8").write("\n".join(s))


# =====================================================================================
# 06: solder side, mirrored
# =====================================================================================
def make_back():
    p = 42.0
    bx, by = 380.0, 230.0
    hx = lambda c: bx + (23 - c) * p     # mirrored
    hy = lambda r: by + r * p
    s = ['<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 2000 1420" font-family="Segoe UI, Arial, sans-serif">',
         '<rect width="2000" height="1420" fill="#fff"/>',
         '<text x="1000" y="48" text-anchor="middle" font-size="34" font-weight="700">MẶT SAU (mặt hàn) MẠCH 2 · đã lật gương: trái ↔ phải</text>',
         '<text x="1000" y="80" text-anchor="middle" font-size="16" fill="#444">2 × ADS1115 trên header cái · tụ 104 · header 4P → 4 dây thẳng tới ESP32 · JST-XH 8P → cáp 8 sợi → tay master</text>']
    b, (X0, Y0, X1, Y1) = board(hx, hy, p, True, True)
    s.append(b)
    for r in range(18):
        s.append(f'<text x="{X0 - 14:.1f}" y="{hy(r) + 4:.1f}" font-size="12" text-anchor="end" fill="#555">{r}</text>')
    for c in range(24):
        s.append(f'<text x="{hx(c):.1f}" y="{Y1 + 28:.1f}" font-size="12" text-anchor="middle" fill="#555">{c}</text>')
    # outlines of parts (seen from the back)
    def outline(c0, c1, r0, r1, label, lx=None, ly=None):
        xa, xb = sorted((hx(c0), hx(c1)))
        s.append(f'<rect x="{xa - 0.5 * p:.1f}" y="{hy(r0) - 0.5 * p:.1f}" width="{xb - xa + p:.1f}" height="{hy(r1) - hy(r0) + p:.1f}" fill="none" stroke="#fff" stroke-width="2" stroke-dasharray="7 5"/>')
        if label:
            s.append(f'<text x="{(xa + xb) / 2:.1f}" y="{hy(r0) - 0.5 * p - 6:.1f}" font-size="14" font-style="italic" text-anchor="middle" fill="#fff">{label}</text>')
    outline(0, 11, 0, 6, "ADS1115 #1 (0x48) · thân module")
    outline(12, 23, 0, 6, "ADS1115 #2 (0x49) · thân module")
    # pin names on the module pin row
    for pins in (ADS1_PINS, ADS2_PINS):
        for c, n in pins.items():
            s.append(f'<text x="{hx(c):.1f}" y="{hy(PIN_ROW) - 0.62 * p:.1f}" font-size="11" font-weight="700" text-anchor="middle" fill="#fff">{n}</text>')
    # bare runs
    holes_bare = set()
    for net, a, b2 in BARE:
        (c0, r0), (c1, r1) = a, b2
        s.append(f'<line x1="{hx(c0)}" y1="{hy(r0)}" x2="{hx(c1)}" y2="{hy(r1)}" stroke="#555" stroke-width="{p * 0.36:.1f}" stroke-linecap="round"/>')
        s.append(f'<line x1="{hx(c0)}" y1="{hy(r0)}" x2="{hx(c1)}" y2="{hy(r1)}" stroke="#c8c8c8" stroke-width="{p * 0.24:.1f}" stroke-linecap="round"/>')
        if c0 == c1:
            for r in range(min(r0, r1), max(r0, r1) + 1):
                holes_bare.add((c0, r))
        else:
            for c in range(min(c0, c1), max(c0, c1) + 1):
                holes_bare.add((c, r0))
    for (c, r) in sorted(holes_bare):
        s.append(f'<circle cx="{hx(c)}" cy="{hy(r)}" r="{p * 0.34:.1f}" fill="#d0d0d0" stroke="#777" stroke-width="1.5"/>')
    # cap legs + connector pins + module pins (soldered points)
    pts = set()
    for a, b2 in CAPS:
        pts.add(a); pts.add(b2)
    for c in list(HDR4) + list(JST8):
        pts.add((c, CONN_ROW))
    for c in list(ADS1_PINS) + list(ADS2_PINS):
        pts.add((c, PIN_ROW))
    for (c, r) in pts:
        s.append(f'<circle cx="{hx(c)}" cy="{hy(r)}" r="{p * 0.34:.1f}" fill="#d0d0d0" stroke="#777" stroke-width="1.5"/>')
    # insulated wires (drawn above). Vertical J wires run beside the column, jogging into the holes.
    for net, path in WIRES:
        (c0, r0), (c1, r1) = path
        col = COL[net]
        dash = ' stroke-dasharray="10 6"' if net.endswith("*") else ""
        if c0 == c1:   # vertical: run 0.42 p to the side so the pads stay visible
            x = hx(c0) - 0.42 * p
            d = f"M{hx(c0)} {hy(r0)} L{x:.1f} {hy(r0) + 0.4 * p:.1f} V{hy(r1) - 0.4 * p:.1f} L{hx(c1)} {hy(r1)}"
        else:          # horizontal: run 0.38 p above the row
            y = hy(r0) - 0.38 * p
            d = f"M{hx(c0)} {hy(r0)} L{hx(c0) + (0.4 * p if hx(c1) > hx(c0) else -0.4 * p):.1f} {y:.1f} H{hx(c1) + (-0.4 * p if hx(c1) > hx(c0) else 0.4 * p):.1f} L{hx(c1)} {hy(r1)}"
        s.append(f'<path d="{d}" stroke="#fff" stroke-width="10" fill="none" stroke-linejoin="round"/>')
        s.append(f'<path d="{d}" stroke="{col}" stroke-width="6" fill="none" stroke-linejoin="round"{dash}/>')
        for (c, r) in path:
            s.append(f'<circle cx="{hx(c)}" cy="{hy(r)}" r="{p * 0.2:.1f}" fill="{col}" stroke="#fff" stroke-width="2"/>')
    # cap symbols (component on top: shown as dashed outline + label)
    for a, b2 in CAPS:
        xa, ya, xb, yb = hx(a[0]), hy(a[1]), hx(b2[0]), hy(b2[1])
        if xa == xb:
            s.append(f'<rect x="{xa + 0.36 * p:.1f}" y="{ya + 0.15 * p:.1f}" width="{0.5 * p:.1f}" height="{yb - ya - 0.3 * p:.1f}" rx="5" fill="none" stroke="#ffd54f" stroke-width="2.5" stroke-dasharray="5 3"/>')
            s.append(f'<text x="{xa + 0.61 * p:.1f}" y="{(ya + yb) / 2 + 4:.1f}" font-size="12" font-weight="700" text-anchor="middle" fill="#ffd54f">C</text>')
        else:
            s.append(f'<rect x="{min(xa, xb) + 0.15 * p:.1f}" y="{ya + 0.36 * p:.1f}" width="{abs(xb - xa) - 0.3 * p:.1f}" height="{0.5 * p:.1f}" rx="5" fill="none" stroke="#ffd54f" stroke-width="2.5" stroke-dasharray="5 3"/>')
            s.append(f'<text x="{(xa + xb) / 2:.1f}" y="{ya + 0.75 * p:.1f}" font-size="12" font-weight="700" text-anchor="middle" fill="#ffd54f">C</text>')
    # connector outlines + labels
    outline(1, 4, 17, 17, None)
    outline(7, 14, 17, 17, None)
    for c, n in HDR4.items():
        s.append(tag(hx(c), hy(17) + 0.95 * p, n, COL[n], 11))
    for c, n in JST8.items():
        s.append(tag(hx(c), hy(17) + 0.95 * p, f"{JST_NO[c]}·{n}", COL[n], 11))
    s.append(f'<text x="{(hx(1) + hx(4)) / 2:.1f}" y="{Y1 + 52:.1f}" font-size="14" font-weight="700" text-anchor="middle">header 4P → ESP32</text>')
    s.append(f'<text x="{(hx(7) + hx(14)) / 2:.1f}" y="{Y1 + 52:.1f}" font-size="14" font-weight="700" text-anchor="middle">JST-XH 8P → tay master</text>')
    # where each connector pin goes (outside the board)
    for c, g in ((1, "3V3"), (2, "GND"), (3, "G7"), (4, "G6")):
        s.append(tag(hx(c), hy(17) + 1.62 * p, "→" + g, "#455a64", 10))
    potof = {"J1": "CA J1", "J2": "CA J2", "J3": "CA J3", "J4": "CA J4", "J5": "CA J5", "GND": "CA ch.1", "3V3": "CA ch.3", "SW": "công tắc"}
    for c, n in JST8.items():
        s.append(tag(hx(c), hy(17) + 1.62 * p, potof[n], "#455a64", 9))
    # cut line at the column-23 end
    s.append(f'<line x1="{X0 + 3:.1f}" y1="{Y0 - 10:.1f}" x2="{X0 + 3:.1f}" y2="{Y1 + 10:.1f}" stroke="#d32f2f" stroke-width="3" stroke-dasharray="10 6"/>')
    s.append(f'<text x="{X0 - 6:.1f}" y="{Y0 - 16:.1f}" font-size="13" font-weight="700" fill="#d32f2f">✂ cắt 1,2 mm mép này (ngoài hàng lỗ, không mất lỗ)</text>')
    # connection table
    TY = 1150
    s.append(f'<text x="330" y="{TY}" font-size="18" font-weight="700">Chân nào đi đâu (CA = chiết áp; chân CA nhìn MẶT SAU, chân xuống: trái 3 · giữa 2 · phải 1)</text>')
    rows = [("JST 1 · J4", "→ CA J4 (cổ tay), chân 2 giữa", COL["J4"]),
            ("JST 2 · J3", "→ CA J3 (khuỷu), chân 2 giữa", COL["J3"]),
            ("JST 3 · J2", "→ CA J2 (vai), chân 2 giữa", COL["J2"]),
            ("JST 4 · J1", "→ CA J1 (đế), chân 2 giữa", COL["J1"]),
            ("JST 5 · GND", "→ chân 1 (phải) cả 5 CA + chân ngoài công tắc phía NHẢ", COL["GND"]),
            ("JST 6 · 3V3", "→ chân 3 (trái) cả 5 CA + chân ngoài công tắc phía HÚT", COL["3V3"]),
            ("JST 7 · SW", "→ chân GIỮA công tắc gạt", COL["SW"]),
            ("JST 8 · J5", "→ CA J5 (xoay giác), chân 2 giữa", COL["J5"])]
    for i, (a, b, col) in enumerate(rows):
        x = 330 if i < 4 else 1000
        y = TY + 34 + (i % 4) * 30
        s.append(tag(x, y, a, col, 13, anchor="start"))
        s.append(f'<text x="{x + 120}" y="{y + 1}" font-size="14">{b}</text>')
    y = TY + 34 + 4 * 30 + 12
    s.append(f'<text x="330" y="{y}" font-size="14"><tspan font-weight="700">Header 4P → ESP32 (4 dây thẳng):</tspan> 3V3 → 3V3 · GND → GND · SCL → G7 · SDA → G6</text>')
    s.append(f'<text x="330" y="{y + 24}" font-size="14"><tspan font-weight="700">Trong hộp:</tspan> hàng 17 (2 giắc) quay về phía mạch hạ áp XL4016; mép cột 0 (header 4P) quay về phía mạch 1 / ESP32; mép đã cắt sát vách.</text>')
    # a few net labels on the board
    lab = [((1, 9.5), "3V3"), ((2, 15.5), "GND"), ((3, 15.5), "SCL"), ((4, 15.5), "SDA"), ((8, 10.45), "GND rail"),
           ((12, 10.5), "3V3"), ((11, 13.5), "GND"), ((17, 14.6), "SW"), ((18, 15.6), "J5"), ((23, 10.5), "GND"),
           ((6.5, 12), "3V3 (dây vỏ)"), ((9, 13), "SCL (dây vỏ)"), ((10, 14), "SDA (dây vỏ)"), ((15.5, 7), "ADDR2→3V3"),
           ((18.5, 8), "A1→3V3 (tuỳ chọn)"), ((18.5, 9), "GND (dây vỏ)")]
    netof = {"3V3": "3V3", "GND": "GND", "SCL": "SCL", "SDA": "SDA", "SW": "SW", "J5": "J5"}
    for (c, r), t in lab:
        key = t.split(" ")[0].split("→")[0]
        col = COL.get(netof.get(key, key), "#333") if key not in ("ADDR2", "A1") else COL["3V3"]
        if key == "GND":
            col = COL["GND"]
        s.append(tag(hx(c), hy(r) + 4, t, col, 11))
    # legend
    L = 1460
    s += [f'<text x="{L}" y="250" font-size="20" font-weight="700">CÁCH ĐỌC</text>',
          f'<circle cx="{L + 10}" cy="285" r="10" fill="#d0d0d0" stroke="#777"/><text x="{L + 30}" y="282" font-size="13">Xám = cầu thiếc / dây đồng trần,</text><text x="{L + 30}" y="299" font-size="13">hàn liền qua mọi lỗ nó đi qua.</text>',
          f'<line x1="{L}" y1="335" x2="{L + 22}" y2="335" stroke="#fff" stroke-width="10"/><line x1="{L}" y1="335" x2="{L + 22}" y2="335" stroke="#8e44ad" stroke-width="6"/>'
          f'<text x="{L + 30}" y="332" font-size="13">Màu viền trắng = dây CÓ VỎ, chỉ hàn ở</text><text x="{L + 30}" y="349" font-size="13">2 đầu (chấm tròn). Được đè qua dây trần.</text>',
          f'<rect x="{L}" y="372" width="22" height="16" fill="none" stroke="#ffd54f" stroke-width="2.5" stroke-dasharray="5 3"/><text x="{L + 30}" y="384" font-size="13">C = tụ 104 cắm ở mặt trên, 2 chân vào 2 lỗ.</text>',
          f'<text x="{L}" y="420" font-size="13">Nét đứt trắng = linh kiện ở mặt trên.</text>',
          f'<text x="{L}" y="440" font-size="13">Số cột dưới board đã đảo (23 → 0) để khớp khi lật.</text>',
          f'<text x="{L}" y="480" font-size="15" font-weight="700">Màu: tím 3V3 · đen GND · cam SCL</text>',
          f'<text x="{L}" y="500" font-size="15" font-weight="700">xanh SDA · J1…J5 · hồng SW</text>',
          f'<text x="{L}" y="545" font-size="15" font-weight="700">Thứ tự hàn gợi ý</text>']
    steps = ["Hàn 2 header cái 10 chân (hàng 6), header 4P, JST 8P.",
             "Hàn 5 tụ 104 (chân dài, cắt sau).",
             "Kéo dây trần (xám) theo hình.",
             "Hàn dây có vỏ: 3V3, GND, SCL, SDA, J1…J4.",
             "Đo thông mạch (xem dưới) TRƯỚC khi cắm ADS.",
             "Cắm 2 module ADS1115 vào header cái."]
    for i, t in enumerate(steps):
        s.append(f'<text x="{L}" y="{572 + i * 22}" font-size="13">{i + 1}. {t}</text>')
    checks = ["3V3 ↔ GND: KHÔNG thông (∞).",
              "SCL ↔ SDA: KHÔNG thông.",
              "J1…J5, SW ↔ GND: KHÔNG thông (khi chưa cắm master).",
              "VDD #1 ↔ VDD #2 ↔ JST 6 ↔ header 3V3: thông.",
              "GND #1 ↔ GND #2 ↔ ADDR #1 ↔ JST 5: thông.",
              "ADDR #2 ↔ 3V3: thông."]
    s.append(f'<text x="{L}" y="{720}" font-size="15" font-weight="700" fill="#b3261e">Đo bằng đồng hồ trước khi cấp điện</text>')
    for i, t in enumerate(checks):
        s.append(f'<text x="{L}" y="{746 + i * 22}" font-size="13">• {t}</text>')
    s.append(f'<text x="{L}" y="{900}" font-size="13" fill="#b3261e" font-weight="700">⚠ Cột 11 (GND) và 12 (3V3) nằm sát nhau</text>')
    s.append(f'<text x="{L}" y="{918}" font-size="13" fill="#b3261e" font-weight="700">từ hàng 9 tới 17: hàn gọn, không để chạm.</text>')
    s.append('</svg>')
    open(os.path.join(OUT, "06_mach2_mat_sau.svg"), "w", encoding="utf-8").write("\n".join(s))


# ---------------- self-check: no two different nets share a hole ----------------
def check():
    owner = {}
    def put(h, net):
        n0 = "3V3" if net == "3V3*" else net
        if h in owner and owner[h] != n0:
            raise SystemExit(f"SHORT at {h}: {owner[h]} vs {n0}")
        owner[h] = n0
    for net, (c0, r0), (c1, r1) in BARE:
        if c0 == c1:
            for r in range(min(r0, r1), max(r0, r1) + 1): put((c0, r), net)
        else:
            for c in range(min(c0, c1), max(c0, c1) + 1): put((c, r0), net)
    for net, path in WIRES:
        for h in path: put(h, net)
    pinnet = {}
    for c, n in ADS1_PINS.items():
        pinnet[(c, PIN_ROW)] = {"VDD": "3V3", "GND": "GND", "SCL": "SCL", "SDA": "SDA", "ADDR": "GND", "A0": "J4", "A1": "J3", "A2": "J2", "A3": "J1"}.get(n)
    for c, n in ADS2_PINS.items():
        pinnet[(c, PIN_ROW)] = {"VDD": "3V3", "GND": "GND", "SCL": "SCL", "SDA": "SDA", "ADDR": "3V3", "A1": "3V3", "A2": "SW", "A3": "J5"}.get(n)
    for c, n in HDR4.items(): pinnet[(c, CONN_ROW)] = n
    for c, n in JST8.items(): pinnet[(c, CONN_ROW)] = n
    for h, want in pinnet.items():
        got = owner.get(h)
        if want is None and got is not None: raise SystemExit(f"pin {h} must be free, has {got}")
        if want is not None and got != want: raise SystemExit(f"pin {h} wants {want}, has {got}")
    # caps: one leg on a signal, other on GND
    for a, b2 in CAPS:
        nets = {owner.get(a), owner.get(b2)}
        if "GND" not in nets or len(nets) != 2: raise SystemExit(f"cap {a}-{b2} nets {nets}")
    # every net must be one connected group
    import collections
    adj = collections.defaultdict(set)
    def link(h1, h2): adj[h1].add(h2); adj[h2].add(h1)
    for net, (c0, r0), (c1, r1) in BARE:
        hs = [(c0, r) for r in range(min(r0, r1), max(r0, r1) + 1)] if c0 == c1 else [(c, r0) for c in range(min(c0, c1), max(c0, c1) + 1)]
        for x, y in zip(hs, hs[1:]): link(x, y)
    for net, path in WIRES: link(path[0], path[1])
    groups = collections.defaultdict(list)
    seen = set()
    for h in owner:
        if h in seen: continue
        st, comp = [h], []
        while st:
            x = st.pop()
            if x in seen: continue
            seen.add(x); comp.append(x); st += list(adj[x])
        groups[owner[h]].append(len(comp))
    for net, g in groups.items():
        if len(g) != 1: raise SystemExit(f"net {net} split into {len(g)} parts {g}")
    print("check OK:", {k: v[0] for k, v in groups.items()})


check()
make_combined()
make_back()
print("written")
