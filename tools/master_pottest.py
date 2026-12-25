"""Test the master arm's pots one at a time, while (re)soldering them: J1 (base) up to J5, then the switch.

Run:  python tools/master_pottest.py [COM4]
Close the arm app, master_sim, master_monitor and master_pins first (one program per serial port).
USB only, no 12 V: only MIMIC 1/0 is sent, nothing moves.

Pick a joint (the next untested one is picked for you), press "Bắt đầu test", then follow the big
text: hands off 4 s, turn slowly end to end and back, hands off 3 s. Result: ĐẠT / ĐẠT (có lưu ý) /
HỎNG with the reasons (see armapp/pot_test.py). Inputs of pots not soldered yet float: ignore them.
Each result is appended to pot_tests.log in the repo root (not in git).
"""
import collections
import sys
import time
from datetime import datetime
from pathlib import Path

from PySide6.QtCore import QPointF, Qt, QTimer
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import (QApplication, QGridLayout, QHBoxLayout, QLabel, QPushButton, QVBoxLayout,
                               QWidget)

sys.path.insert(0, str(Path(__file__).resolve().parent))
from armapp import settings as cfg  # noqa: E402
from armapp.master_board import find_port, use_port  # noqa: E402
from armapp import pot_test as pt  # noqa: E402
from armapp.joint_watch import COLORS, JointWatch  # noqa: E402
from armapp.master_filter import (ADS_INPUTS, SOURCE, CleanPots, apply_map, channel_map, explain_bus,  # noqa: E402
                                  switch_counts)
from armapp.main_window import MASTER  # noqa: E402
from armapp.master_link import Link, switch_to, to_arm_app  # noqa: E402

LOG = Path(__file__).resolve().parents[1] / "pot_tests.log"
NAMES = ["J1 ĐẾ", "J2 VAI", "J3 KHUỶU", "J4 CỔ TAY", "J5 ĐẦU XOAY", "CÔNG TẮC"]
SKIP = set() if MASTER.get("j5", True) else {4}   # J5 left out for now (MASTER in main_window.py)
TRACE_S = 10.0


class Trace(QWidget):
    """Last TRACE_S seconds of one input, raw. y auto-zooms so noise is visible (at least 4 deg tall)."""

    def __init__(self):
        super().__init__()
        self.pts = collections.deque()
        self.setMinimumSize(500, 220)

    def add(self, t, v, clean=None):
        """clean: the filtered value, None = draw the raw line only."""
        self.pts.append((t, v, clean))
        while self.pts and t - self.pts[0][0] > TRACE_S:
            self.pts.popleft()

    def clear(self):
        self.pts.clear()

    def paintEvent(self, _):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.fillRect(0, 0, w, h, QColor("#0d1117"))
        if len(self.pts) < 2:
            p.setPen(QColor("#6e7681"))
            p.drawText(self.rect(), Qt.AlignCenter, "chưa có số đo")
            return
        vs = [v for _, v, _ in self.pts]
        lo, hi = min(vs), max(vs)
        need = 4 * pt.COUNTS_PER_DEG
        if hi - lo < need:
            mid = (hi + lo) / 2
            lo, hi = mid - need / 2, mid + need / 2
        pad = (hi - lo) * 0.08
        lo, hi = lo - pad, hi + pad
        t1 = self.pts[-1][0]

        def xy(t, v):
            return QPointF(w - (t1 - t) / TRACE_S * w, h - (v - lo) / (hi - lo) * h)

        for rail in (0, pt.FULL):           # 0 V / 3.3 V lines when in view
            if lo <= rail <= hi:
                p.setPen(QPen(QColor("#ff7b72"), 1, Qt.DashLine))
                y = xy(t1, rail).y()
                p.drawLine(0, int(y), w, int(y))
        both = self.pts[-1][2] is not None
        p.setPen(QPen(QColor("#4b5563" if both else "#58a6ff"), 1.5))
        pts = [xy(t, v) for t, v, _ in self.pts]
        for a, b in zip(pts, pts[1:]):
            p.drawLine(a, b)
        if both:
            p.setPen(QPen(QColor("#3fb950"), 2.5))
            pts = [xy(t, c) for t, _, c in self.pts if c is not None]
            for a, b in zip(pts, pts[1:]):
                p.drawLine(a, b)
        p.setPen(QColor("#8b949e"))
        p.drawText(6, 16, f"{hi / pt.FULL * 3.3:.3f} V")
        p.drawText(6, h - 6, f"{lo / pt.FULL * 3.3:.3f} V   (cao {pt.deg(hi - lo):.1f}°, {TRACE_S:.0f} s gần nhất)")


class PotTester(QWidget):
    def __init__(self, port):
        super().__init__()
        self.setWindowTitle(f"Test từng chiết áp tay master — {port}")
        self.setStyleSheet("QWidget{background:#14171c;color:#e6e6e6} QPushButton{padding:6px 14px}")
        self.port = port
        self.link = Link(port)
        self.cmap = channel_map(cfg.load())
        self.buf = b""
        self.last_ok = 0.0
        self.last_ask = 0.0
        self.err = ""
        self.row = [None] * 7
        self.watch = [JointWatch() for _ in range(6)]
        self.clean = CleanPots()
        self.cleaned = [None] * 5
        self.test = pt.PotTest()
        self.sel = 0
        self.results = {}                # role -> (verdict, time text)

        big = QFont()
        big.setPointSize(13)
        huge = QFont()
        huge.setPointSize(20)
        huge.setBold(True)
        mono = QFont("Consolas")
        mono.setPointSize(11)

        self.status = QLabel("Đang chờ dữ liệu…")
        self.status.setWordWrap(True)

        # joint picker
        pick = QHBoxLayout()
        self.pick_btns = []
        for r, n in enumerate(NAMES):
            b = QPushButton(n)
            b.setFont(big)
            b.setMinimumHeight(54)
            b.clicked.connect(lambda _=False, r=r: self.choose(r))
            b.setVisible(r not in SKIP)
            pick.addWidget(b)
            self.pick_btns.append(b)

        self.title = QLabel()
        self.title.setFont(huge)
        self.task = QLabel()
        self.task.setFont(big)
        self.task.setWordWrap(True)
        self.task.setMinimumHeight(70)
        self.live = QLabel()
        self.live.setFont(mono)
        self.trace = Trace()

        self.b_start = QPushButton("Bắt đầu test")
        self.b_start.setFont(big)
        self.b_start.clicked.connect(self.start)
        self.b_done = QPushButton("Xoay xong")
        self.b_done.setToolTip("Kết thúc bước xoay ngay (bình thường tự kết thúc khi bạn dừng tay 1,5 s)")
        self.b_done.clicked.connect(lambda: self.test.finish_sweep(time.monotonic()))
        self.b_stop = QPushButton("Dừng")
        self.b_stop.clicked.connect(self.stop)
        self.b_next = QPushButton("Sang khớp tiếp →")
        self.b_next.clicked.connect(self.next_role)
        b_restart = QPushButton("Khởi động lại kết nối")
        b_restart.setToolTip("Mở lại cổng, gỡ + quét lại bus I2C, đọc lại từ đầu")
        b_restart.clicked.connect(self.restart)
        b_sim = QPushButton("Mở mô phỏng tay máy")
        b_sim.clicked.connect(lambda: switch_to("master_sim.py", self.port, self))
        btns = QHBoxLayout()
        for b in (self.b_start, self.b_done, self.b_stop, self.b_next):
            btns.addWidget(b)
        self.b_filter = QPushButton("Lọc nhiễu: BẬT")
        self.b_filter.setCheckable(True)
        self.b_filter.setChecked(True)
        self.b_filter.setToolTip("Xanh lá = sau lọc, xám = số thô. Bài test ĐẠT / HỎNG luôn chấm trên số thô, "
                                 "để không che lỗi dây.")
        self.b_filter.toggled.connect(self.set_filter)
        btns.addWidget(self.b_filter)
        btns.addStretch()
        btns.addWidget(b_restart)
        btns.addWidget(b_sim)
        b_app = QPushButton("Về điều khiển Xbox")
        b_app.setToolTip("Đóng cửa sổ này, mở app tay máy (tay cầm Xbox) trên cùng cổng")
        b_app.clicked.connect(lambda: to_arm_app(self.port, self))
        btns.addWidget(b_app)

        self.result = QLabel()
        self.result.setFont(big)
        self.result.setWordWrap(True)
        self.result.setTextFormat(Qt.RichText)

        # all inputs, live (so a pot being soldered can be watched without starting a test)
        grid = QGridLayout()
        for c, t in enumerate(["Khớp", "Đầu vào", "Điện áp", "Đang là", "", "Kết quả test"]):
            lab = QLabel(t)
            lab.setStyleSheet("color:#8b949e")
            grid.addWidget(lab, 0, c)
        self.rows = []
        for r in range(6):
            labs = [QLabel(NAMES[r]), QLabel(ADS_INPUTS[self.cmap[r]]), QLabel("–"), QLabel("–"), QLabel(),
                    QLabel("chưa test")]
            labs[0].setFont(big)
            for lab in labs[2:]:
                lab.setFont(mono)
            for c, wdg in enumerate(labs):
                grid.addWidget(wdg, r + 1, c)
            self.rows.append(labs)
        grid.setColumnStretch(4, 1)
        note = QLabel("Chiết áp chưa hàn thì đầu vào của nó để hở, số nhảy lung tung: bình thường, bỏ qua. "
                      f"Mỗi kết quả được ghi thêm vào {LOG.name} ở thư mục repo.")
        note.setStyleSheet("color:#8b949e")
        note.setWordWrap(True)

        lay = QVBoxLayout(self)
        lay.addWidget(self.status)
        lay.addLayout(pick)
        lay.addWidget(self.title)
        lay.addWidget(self.task)
        lay.addWidget(self.live)
        lay.addWidget(self.trace, 1)
        lay.addLayout(btns)
        lay.addWidget(self.result)
        lay.addLayout(grid)
        lay.addWidget(note)
        avail = QApplication.primaryScreen().availableGeometry()
        self.resize(min(1200, avail.width() - 40), min(900, avail.height() - 40))
        self.choose(0)
        self.timer = QTimer(self, interval=30, timeout=self.poll)
        self.timer.start()

    def set_filter(self, on):
        self.b_filter.setText("Lọc nhiễu: " + ("BẬT" if on else "TẮT"))
        self.trace.clear()

    # ---------- test flow ----------

    def choose(self, r):
        if self.test.running:
            return
        self.sel = r
        self.test.reset(None, set())
        self.trace.clear()
        self.title.setText(f"Đang chọn: {NAMES[r]}  ({ADS_INPUTS[self.cmap[r]]})")
        if r == 5:
            self.task.setText("Hàn xong công tắc thì bấm \"Bắt đầu test\", rồi gạt công tắc bật / tắt "
                              f"{pt.SWITCH_FLIPS // 2} lần.")
        else:
            self.task.setText(f"Hàn xong {NAMES[r]}, để khớp ở khoảng giữa hành trình, buông tay, bấm \"Bắt đầu test\". "
                              "Trong lúc hàn có thể nhìn đồ thị bên dưới.")
        self.result.setText(self.result_html(r))

    def start(self):
        passed = {r for r, (v, *_) in self.results.items() if v != pt.FAIL and r < 5}
        self.test.start(self.sel, passed, time.monotonic())
        self.trace.clear()
        self.result.setText("")

    def stop(self):
        if self.test.running:
            self.test.reset(None, set())
            self.choose(self.sel)

    def next_role(self):
        if self.test.running:
            return
        left = [r for r in range(6) if r > self.sel and r not in SKIP and self.results.get(r, (None,))[0] in (None, pt.FAIL)]
        self.choose(left[0] if left else 5)

    def finished(self):
        tst = self.test
        when = datetime.now().strftime("%d/%m %H:%M")
        self.results[self.sel] = (tst.verdict, when, list(tst.problems), list(tst.notes), dict(tst.metrics))
        met = ", ".join(f"{k}={v:.2f}" if isinstance(v, float) else f"{k}={v}" for k, v in tst.metrics.items()
                        if v is not None)
        try:
            with LOG.open("a", encoding="utf-8") as f:
                f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S}  {NAMES[self.sel]:12s} {ADS_INPUTS[self.cmap[self.sel]]}  "
                        f"{pt.VERDICT_TEXT[tst.verdict]:15s} {met}\n")
                for s in tst.problems + tst.notes:
                    f.write(f"      - {s}\n")
        except OSError:
            pass
        self.result.setText(self.result_html(self.sel))
        if tst.verdict == pt.FAIL:
            self.task.setText("HỎNG: xem lý do bên dưới, sửa mối hàn rồi bấm \"Bắt đầu test\" để test lại.")
        else:
            self.task.setText("Xong khớp này. Bấm \"Sang khớp tiếp →\" để hàn / test khớp sau, hoặc \"Bắt đầu test\" "
                              "để test lại.")

    def result_html(self, r):
        if r not in self.results:
            return ""
        v, when, problems, notes, m = self.results[r]
        lines = [f"<span style='color:{pt.VERDICT_COLOR[v]};font-size:22pt;font-weight:bold'>{NAMES[r]}: "
                 f"{pt.VERDICT_TEXT[v]}</span> <span style='color:#8b949e'>({when})</span>"]
        if r < 5:
            parts = []
            if m.get("p2p1") is not None:
                parts.append(f"để yên: rung {m['p2p1']:.2f}°")
            if m.get("span") is not None:
                parts.append(f"xoay được {m['span']:.0f}°")
            if m.get("jumps") is not None:
                parts.append(f"nhảy cóc {m['jumps']}, gai {m['spikes_sweep']}")
            if m.get("p2p2") is not None:
                parts.append(f"để yên lần 2: rung {m['p2p2']:.2f}°")
            lines.append("<span style='color:#8b949e'>" + " · ".join(parts) + "</span>")
        for s in problems:
            lines.append(f"<span style='color:#ff7b72'>✗ {s}</span>")
        for s in notes:
            lines.append(f"<span style='color:#f0b429'>⚠ {s}</span>")
        return "<br>".join(lines)

    def phase_text(self, now):
        tst = self.test
        e = tst.elapsed(now)
        n = NAMES[self.sel]
        if tst.phase == pt.STILL1:
            return f"1/3  BUÔNG TAY, để yên {n}…  còn {max(0, pt.STILL_S - e):.0f} s"
        if tst.phase == pt.SWEEP:
            span = tst.sweep_span()
            more = (f"đã xoay {span:.0f}° / cần {pt.MIN_SPAN:.0f}°" if span < pt.MIN_SPAN
                    else f"đã xoay {span:.0f}°: đủ. Đưa về giữa rồi buông tay (hoặc bấm \"Xoay xong\")")
            return f"2/3  XOAY CHẬM {n} từ đầu này sang đầu kia rồi về giữa.  {more}"
        if tst.phase == pt.STILL2:
            return f"3/3  BUÔNG TAY lần nữa, để yên…  còn {max(0, pt.STILL2_S - e):.0f} s"
        if tst.phase == pt.SWITCH:
            return (f"GẠT CÔNG TẮC bật / tắt: đã thấy {tst.flips}/{pt.SWITCH_FLIPS} lần đổi  "
                    f"(còn {max(0, pt.SWITCH_MAX_S - e):.0f} s)")
        return None

    # ---------- serial ----------

    def restart(self):
        self.buf = b""
        self.err = ""
        self.last_ok = 0.0
        self.last_ask = time.monotonic()
        self.clean.reset()
        self.row = [None] * 7
        self.watch = [JointWatch() for _ in range(6)]
        self.stop()
        self.trace.clear()
        self.link.restart()

    def poll(self):
        self.buf += self.link.read()
        now = time.monotonic()
        if self.link.ser is not None and now - self.last_ok > 1.0 and now - self.last_ask > 1.0:
            self.link.write(b"MIMIC 1\n")
            self.last_ask = now
        *done, self.buf = self.buf.split(b"\n")
        for raw in done:
            ln = raw.decode(errors="replace").strip()
            if self.link.note_line(ln):
                continue
            if explain_bus(ln):
                self.err = explain_bus(ln)
            elif ln.startswith("A ERR"):
                self.err = ln
                continue
            if not ln.startswith("A "):
                continue
            try:
                vals = [int(v) for v in ln.split()[1:8]]
            except ValueError:
                continue
            if len(vals) < 7:
                continue
            self.last_ok = now
            self.row = apply_map(vals, self.cmap)
            for r in range(6):
                self.watch[r].feed(self.row[r], now)
            self.cleaned = self.clean.feed(self.row[:5], now)
            v = self.row[self.sel]
            if v is not None and v >= 0:
                show = self.b_filter.isChecked() and self.sel < 5
                self.trace.add(now, v, self.cleaned[self.sel] if show else None)
            self.test.feed(self.row, now)
        if self.test.running and self.test.tick(now):
            self.finished()
        self.render(now)

    def render(self, now):
        alive = now - self.last_ok < 0.3
        i2c = f"   Kiểm tra I2C: {self.link.i2c}" if self.link.i2c else ""
        if self.link.status():
            self.status.setText(self.link.status())
            self.status.setStyleSheet("color:#ff7b72")
        elif alive:
            self.status.setText(f"Đang nhận dữ liệu từ {SOURCE[0]}." + i2c)
            self.status.setStyleSheet("color:#3fb950")
        else:
            self.status.setText("Không có dữ liệu. " + (f"Board báo: {self.err}. " if self.err else "")
                                + "Bấm \"Khởi động lại kết nối\"; vẫn không được: kiểm tra dây I2C, cáp USB, "
                                "đã đóng app khác chưa." + i2c)
            self.status.setStyleSheet("color:#ff7b72")
        running = self.test.running
        txt = self.phase_text(now)
        if txt:
            self.task.setText(txt)
            self.task.setStyleSheet("color:#58a6ff;font-weight:bold")
        else:
            self.task.setStyleSheet("")
        self.b_start.setEnabled(not running)
        self.b_start.setText(("Test lại " if self.sel in self.results else "Bắt đầu test ") + NAMES[self.sel])
        self.b_done.setEnabled(self.test.phase == pt.SWEEP)
        self.b_stop.setEnabled(running)
        self.b_next.setEnabled(not running)
        for r, b in enumerate(self.pick_btns):
            v = self.results.get(r, (None,))[0]
            col = pt.VERDICT_COLOR[v]
            sel = r == self.sel
            b.setEnabled(not running or sel)
            b.setStyleSheet(f"background:{'#2d333b' if sel else '#1c2128'};color:{col};"
                            f"border:{3 if sel else 1}px solid {col if v or sel else '#30363d'};font-weight:bold")
        v = self.row[self.sel]
        if v is None or v < 0:
            self.live.setText(f"{NAMES[self.sel]}: –")
        else:
            w = self.watch[self.sel]
            self.live.setText(f"{NAMES[self.sel]}: {v:6d}  =  {v / pt.FULL * 3.3:5.3f} V   "
                              f"(rung 2 s gần nhất: {w.rough:.2f}°, gai: {w.spikes})" + self.clean_text())
        for r, (_, _, volt, st, why, res) in enumerate(self.rows):
            if r in SKIP:
                st.setText("KHÔNG DÙNG")
                res.setText("tạm bỏ")
                continue
            w = self.watch[r]
            w.update(now, alive)
            x = self.row[r]
            volt.setText("–" if x is None or x < 0 else f"{x / pt.FULL * 3.3:5.3f} V")
            if r == 5:
                s = None if x is None else switch_counts(x)
                volt.setText("–" if x is None else f"{max(0, x) / pt.FULL * 3.3:5.3f} V")
                state = None if s is None else ("HÚT" if s >= pt.SW_HIGH else "NHẢ" if s <= pt.SW_LOW
                                                else "LƯNG CHỪNG")
                st.setText(state or "–")
                st.setStyleSheet(f"color:{'#ff7b72' if state == 'LƯNG CHỪNG' else '#e6e6e6'}")
                why.setText("")
            else:
                st.setText(w.state or "–")
                st.setStyleSheet(f"color:{COLORS[w.state]};font-weight:bold")
                why.setText(w.why)
            vv, when = self.results.get(r, (None, ""))[:2]
            res.setText(f"{pt.VERDICT_TEXT[vv]}  {when}" if vv else "chưa test")
            res.setStyleSheet(f"color:{pt.VERDICT_COLOR[vv]};font-weight:bold")
        self.trace.update()

    def clean_text(self):
        if not self.b_filter.isChecked() or self.sel >= 5 or self.cleaned[self.sel] is None:
            return ""
        c = self.cleaned[self.sel]
        return f"   SAU LỌC: {c / pt.FULL * 3.3:5.3f} V" + (
            "  CÓ NHIỄU (vẫn bám theo)" if self.clean.noisy[self.sel] else "")

    def closeEvent(self, e):
        self.link.close()
        super().closeEvent(e)


def main():
    port = sys.argv[1] if len(sys.argv) > 1 else find_port() or "COM4"
    use_port(port)
    app = QApplication(sys.argv)
    w = PotTester(port)
    w.show()
    sys.exit(app.exec())


if __name__ == "__main__":
    main()
