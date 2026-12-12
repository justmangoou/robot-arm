"""Serial bridge so the control page runs inside VS Code's Simple Browser (which has no Web Serial).

Holds the board's COM port and serves tools/arm_control.html on http://localhost:8765
  GET  /        the control page
  GET  /events  board output as Server-Sent Events ("line" = text, "port" = connection state)
  POST /send    body = one console command

Run (VS Code task "Arm control", or):  python tools/arm_bridge.py [COMx]
Stop it before `pio run -t upload`: only one program can hold the port.
Requires: pip install pyserial
"""
import json
import queue
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import serial
import serial.tools.list_ports

HTTP_PORT = 8765
PAGE = Path(__file__).with_name("arm_control.html")
ESPRESSIF_VID = 0x303A  # ESP32-C3 built-in USB


class Board:
    """Keeps the serial port open, reopening it after a reset or unplug."""

    def __init__(self, port_name=None):
        self.port_name = port_name
        self.ser = None
        self.lock = threading.Lock()
        self.clients = set()
        self.clients_lock = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _find_port(self):
        if self.port_name:
            return self.port_name
        for p in serial.tools.list_ports.comports():
            if p.vid == ESPRESSIF_VID:
                return p.device
        return None

    def _run(self):
        buf = b""
        while True:
            if self.ser is None:
                name = self._find_port()
                try:
                    if not name:
                        raise serial.SerialException("no board found")
                    self.ser = serial.Serial(name, 115200, timeout=0.05)
                    self.broadcast("port", name)
                    print(f"connected {name}", flush=True)
                except serial.SerialException:
                    time.sleep(1)
                    continue
            try:
                buf += self.ser.read(512)
            except (serial.SerialException, OSError):
                self._drop()
                continue
            *lines, buf = buf.split(b"\n")
            for line in lines:
                self.broadcast("line", line.decode(errors="replace").rstrip("\r"))

    def _drop(self):
        with self.lock:
            try:
                self.ser.close()
            except Exception:
                pass
            self.ser = None
        self.broadcast("port", "")
        print("disconnected", flush=True)

    def send(self, cmd):
        with self.lock:
            if self.ser is None:
                return False
            try:
                self.ser.write((cmd.strip() + "\n").encode())
                return True
            except (serial.SerialException, OSError):
                return False

    def broadcast(self, kind, data):
        msg = f"event: {kind}\ndata: {json.dumps(data)}\n\n".encode()
        with self.clients_lock:
            for q in self.clients:
                q.put(msg)

    def port_label(self):
        return self.ser.port if self.ser else ""


class Handler(BaseHTTPRequestHandler):
    board: Board = None

    def log_message(self, *args):  # keep the terminal quiet
        pass

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            body = PAGE.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
        elif self.path == "/events":
            self._events()
        else:
            self.send_error(404)

    def _events(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        q = queue.Queue()
        with self.board.clients_lock:
            self.board.clients.add(q)
        try:
            label = self.board.port_label()
            self.wfile.write(f"event: port\ndata: {json.dumps(label)}\n\n".encode())
            self.wfile.flush()
            while True:
                try:
                    msg = q.get(timeout=15)
                except queue.Empty:
                    msg = b": ping\n\n"  # notices a closed tab
                self.wfile.write(msg)
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        finally:
            with self.board.clients_lock:
                self.board.clients.discard(q)

    def do_POST(self):
        if self.path != "/send":
            self.send_error(404)
            return
        length = int(self.headers.get("Content-Length", 0))
        cmd = self.rfile.read(length).decode(errors="replace")
        ok = self.board.send(cmd)
        self.send_response(204 if ok else 503)
        self.end_headers()


def main():
    Handler.board = Board(sys.argv[1] if len(sys.argv) > 1 else None)
    server = ThreadingHTTPServer(("127.0.0.1", HTTP_PORT), Handler)
    server.daemon_threads = True
    print(f"Arm control: http://localhost:{HTTP_PORT}  (Ctrl+C to stop)", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
