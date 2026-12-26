"""
Tram tuning PID tren Raspberry Pi 4: ket noi PX4 qua UART, tu tai ULog sau khi ha canh, chay tune/pi_tune.py,
va phuc vu giao dien web de theo doi / xac nhan ghi gains tu mat dat qua WiFi.

Phi cong bay va tu danh can kich thich roll/pitch; Pi khong gui lenh dieu khien nao cho PX4.

Vi du:
  python3 main.py                                  # /dev/serial0 @ 921600, web o cong 8080
  python3 main.py --device /dev/ttyAMA0 --baud 57600
  python3 main.py --device udpin:0.0.0.0:14540     # thu voi PX4 SITL
Mo trinh duyet: http://<ip cua Pi>:8080   (hotspot cua Pi: http://10.42.0.1:8080)
"""
import argparse
import json
import math
import os
import sys
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from connection import Link  # noqa: E402
from station import Station  # noqa: E402


def clean(o):
    """NaN/Infinity -> None: JSON chuan (trinh duyet) khong doc duoc NaN/Infinity ma Python ghi ra."""
    if isinstance(o, float):
        return o if math.isfinite(o) else None
    if isinstance(o, dict):
        return {k: clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    return o


def make_handler(station):
    class Handler(BaseHTTPRequestHandler):
        server_version = "PiTune/1.0"

        def log_message(self, *args):                            # khong in moi request ra man hinh
            pass

        def _send(self, code, body, ctype="application/json; charset=utf-8", extra=None):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            for k, v in (extra or {}).items():
                self.send_header(k, v)
            self.end_headers()
            self.wfile.write(body)

        def _json(self, code, obj):
            self._send(code, json.dumps(clean(obj), default=float, allow_nan=False).encode())

        def do_GET(self):
            path = self.path.split("?")[0]
            if path in ("/", "/index.html"):
                with open(os.path.join(HERE, "web", "index.html"), "rb") as f:
                    return self._send(200, f.read(), "text/html; charset=utf-8")
            if path == "/api/state":
                return self._json(200, station.state())
            if path.startswith("/dl/"):                          # tai file .ulg ve may mat dat
                name = os.path.basename(path[4:])
                full = os.path.join(station.logs_dir, name)
                if name.endswith(".ulg") and os.path.isfile(full):
                    self.send_response(200)
                    self.send_header("Content-Type", "application/octet-stream")
                    self.send_header("Content-Length", str(os.path.getsize(full)))
                    self.send_header("Content-Disposition", f'attachment; filename="{name}"')
                    self.end_headers()
                    with open(full, "rb") as f:
                        while chunk := f.read(65536):
                            self.wfile.write(chunk)
                    return
            self._json(404, {"ok": False, "msg": "Khong tim thay"})

        def do_POST(self):
            if self.path != "/api/action":
                return self._json(404, {"ok": False, "msg": "Khong tim thay"})
            # bat buoc JSON: trang web la khac khong the gui cheo sang duoc
            if "application/json" not in self.headers.get("Content-Type", ""):
                return self._json(415, {"ok": False, "msg": "Can Content-Type: application/json"})
            try:
                n = int(self.headers.get("Content-Length", 0))
                req = json.loads(self.rfile.read(min(n, 65536)) or b"{}")
                msg = station.action(req)
                self._json(200, {"ok": True, "msg": msg})
            except Exception as e:
                self._json(400, {"ok": False, "msg": str(e)})
    return Handler


def main():
    for stream in (sys.stdout, sys.stderr):                      # thong bao co dau tieng Viet: khong de loi ma hoa console
        if hasattr(stream, "reconfigure"):
            stream.reconfigure(encoding="utf-8", errors="replace")
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="/dev/serial0", help="cong UART hoac chuoi ket noi mavutil (udpin:..., tcp:...)")
    ap.add_argument("--baud", type=int, default=921600, help="phai trung SER_TEL2_BAUD tren PX4")
    ap.add_argument("--host", default="0.0.0.0")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--data", default=os.path.join(HERE, "data"), help="noi luu log, ket qua, sao luu gains")
    ap.add_argument("--min-flight", type=float, default=30.0, help="chuyen bay ngan hon so giay nay thi khong tu dong tai log")
    ap.add_argument("--tune-script", help="duong dan pi_tune.py (mac dinh: ../tune/pi_tune.py)")
    a = ap.parse_args()

    station = Station(Link(a.device, a.baud), a.data, a.tune_script, a.min_flight)
    station.start()
    srv = ThreadingHTTPServer((a.host, a.port), make_handler(station))
    srv.daemon_threads = True
    station.event(f"Giao dien web: http://{a.host}:{a.port}   pi_tune: {station.tune_script}")
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
