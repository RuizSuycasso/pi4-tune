"""
Ket noi MAVLink giua Raspberry Pi va PX4 qua UART (pymavlink).

Module nay: nghe telemetry, tai log, doc/ghi tham so (khi da disarm). Khong bao gio gui lenh arm/disarm.
Setpoint Offboard va lenh xin tro ve che do cu chi do excite.py gui (qua send()), khi phi cong da tu gat sang Offboard.

Mot luong doc duy nhat so huu cong serial; cac module khac nhan ban tin qua listen() va gui qua send() (co khoa).
"""
import contextlib
import math
import queue
import struct
import threading
import time

from pymavlink import mavutil

M = mavutil.mavlink
HEARTBEAT_TIMEOUT_S = 3.0


class LinkError(RuntimeError):
    pass


class Link:
    def __init__(self, device="/dev/serial0", baud=921600, on_event=None, on_arm_change=None):
        self.device, self.baud = device, baud
        self.on_event = on_event or (lambda text: None)
        self.on_arm_change = on_arm_change or (lambda armed: None)
        self.mav = None
        self.tsys, self.tcomp = 1, M.MAV_COMP_ID_AUTOPILOT1
        self._tx = threading.Lock()
        self._listeners = []
        self._ll = threading.Lock()
        self._stop = threading.Event()
        self._last_hb = 0.0
        self._armed = None
        self._open_error = None
        self._st = threading.Lock()
        self._state = {"armed": False, "mode": "?", "is_px4": None, "roll": None, "pitch": None, "yaw": None,
                       "rollspeed": None, "pitchspeed": None, "yawspeed": None, "alt": None,
                       "voltage": None, "battery_pct": None, "gps_fix": None, "gps_sats": None, "landed": None}

    # ------------------------------------------------------------ vong doi
    def start(self):
        threading.Thread(target=self._reader, name="mav-reader", daemon=True).start()
        threading.Thread(target=self._heartbeat, name="mav-heartbeat", daemon=True).start()

    def stop(self):
        self._stop.set()

    @property
    def connected(self):
        return self.mav is not None and time.monotonic() - self._last_hb < HEARTBEAT_TIMEOUT_S

    @property
    def armed(self):
        return bool(self._armed)

    def snapshot(self):
        with self._st:
            s = dict(self._state)
        s["connected"] = self.connected
        s["heartbeat_age_s"] = round(time.monotonic() - self._last_hb, 1) if self._last_hb else None
        s["device"], s["baud"], s["open_error"] = self.device, self.baud, self._open_error
        return s

    # ------------------------------------------------------------ gui / nhan
    def send(self, name, *args):
        """Gui 1 ban tin: send('param_request_read', tsys, tcomp, b'NAME', -1)."""
        mav = self.mav
        if mav is None:
            raise LinkError("Chua mo duoc cong MAVLink")
        with self._tx:
            getattr(mav.mav, name + "_send")(*args)

    @contextlib.contextmanager
    def listen(self, *types):
        """with link.listen('LOG_DATA') as q: q.get(timeout=1)"""
        item = (frozenset(types), queue.Queue())
        with self._ll:
            self._listeners.append(item)
        try:
            yield item[1]
        finally:
            with self._ll:
                self._listeners.remove(item)

    def require_ready(self):
        if not self.connected:
            raise LinkError("Mat ket noi voi PX4 (khong co heartbeat)")
        if self.armed:
            raise LinkError("UAV dang ARM: khong thao tac voi PX4 khi dang bay")

    # ------------------------------------------------------------ tham so
    def param_get(self, name, timeout=1.5, retries=4):
        with self.listen("PARAM_VALUE") as q:
            for _ in range(retries):
                self.send("param_request_read", self.tsys, self.tcomp, name.encode(), -1)
                v = self._wait_param(q, name, timeout)
                if v is not None:
                    return v
        raise LinkError(f"Khong doc duoc tham so {name}")

    def param_set_float(self, name, value, timeout=1.5, retries=4):
        """Ghi tham so kieu float va kiem tra gia tri PX4 bao lai. Tra ve gia tri PX4 dang giu."""
        value = float(value)
        if not math.isfinite(value):
            raise ValueError(f"{name}: gia tri khong hop le")
        with self.listen("PARAM_VALUE") as q:
            for _ in range(retries):
                self.send("param_set", self.tsys, self.tcomp, name.encode(), value, M.MAV_PARAM_TYPE_REAL32)
                v = self._wait_param(q, name, timeout)
                if v is not None and abs(v - value) <= 1e-6 + 1e-5 * abs(value):
                    return v
        raise LinkError(f"PX4 khong xac nhan da ghi {name}={value}")

    @staticmethod
    def _wait_param(q, name, timeout):
        end = time.monotonic() + timeout
        while True:
            left = end - time.monotonic()
            if left <= 0:
                return None
            try:
                m = q.get(timeout=left)
            except queue.Empty:
                return None
            pid = m.param_id
            if isinstance(pid, bytes):
                pid = pid.decode("ascii", "ignore")
            if pid.rstrip("\x00") != name:
                continue
            if m.param_type == M.MAV_PARAM_TYPE_INT32:      # PX4 dong goi int32 theo byte trong truong float
                return float(struct.unpack("<i", struct.pack("<f", m.param_value))[0])
            return float(m.param_value)

    # ------------------------------------------------------------ luong nen
    def _heartbeat(self):
        while not self._stop.wait(1.0):
            try:
                self.send("heartbeat", M.MAV_TYPE_ONBOARD_CONTROLLER, M.MAV_AUTOPILOT_INVALID, 0, 0, M.MAV_STATE_ACTIVE)
            except Exception:
                pass

    def _reader(self):
        while not self._stop.is_set():
            if self.mav is None:
                try:
                    self.mav = mavutil.mavlink_connection(self.device, baud=self.baud, source_system=1,
                                                          source_component=M.MAV_COMP_ID_ONBOARD_COMPUTER)
                    self._open_error = None
                    self.on_event(f"Da mo {self.device} @ {self.baud}")
                except Exception as e:
                    if self._open_error != str(e):
                        self.on_event(f"Khong mo duoc {self.device}: {e}")
                    self._open_error = str(e)
                    self._stop.wait(2.0)
                    continue
            try:
                msg = self.mav.recv_match(blocking=True, timeout=0.1)
            except Exception as e:
                self.on_event(f"Loi doc MAVLink: {e}; mo lai cong")
                with contextlib.suppress(Exception):
                    self.mav.close()
                self.mav = None
                self._stop.wait(1.0)
                continue
            if msg is None:
                continue
            t = msg.get_type()
            if t == "BAD_DATA":
                continue
            try:
                self._handle(msg, t)
            except Exception as e:                                # mot ban tin loi khong duoc lam chet luong doc
                self.on_event(f"Loi xu ly {t}: {e!r}")
            with self._ll:
                targets = [q for types, q in self._listeners if t in types]
            for q in targets:
                q.put(msg)

    def _handle(self, msg, t):
        if t == "HEARTBEAT":
            # chi nhan heartbeat cua autopilot (bo qua GCS/thiet bi khac duoc chuyen tiep)
            if msg.get_srcComponent() != M.MAV_COMP_ID_AUTOPILOT1 or msg.autopilot == M.MAV_AUTOPILOT_INVALID:
                return
            first = not self.connected
            self._last_hb = time.monotonic()
            self.tsys, self.tcomp = msg.get_srcSystem(), msg.get_srcComponent()
            self.mav.mav.srcSystem = self.tsys                   # may tinh dong hanh dung chung sysid voi UAV
            armed = bool(msg.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
            with self._st:
                self._state.update(armed=armed, mode=mavutil.mode_string_v10(msg),
                                   is_px4=msg.autopilot == M.MAV_AUTOPILOT_PX4)
            if first:
                self.on_event(f"Co heartbeat tu autopilot (sysid {self.tsys})")
            if armed != self._armed:
                prev, self._armed = self._armed, armed
                if prev is not None or armed:
                    self.on_arm_change(armed)
            return
        if msg.get_srcSystem() != self.tsys:
            return
        upd = None
        if t == "ATTITUDE":
            upd = {k: math.degrees(getattr(msg, k)) for k in ("roll", "pitch", "yaw", "rollspeed", "pitchspeed", "yawspeed")}
        elif t == "LOCAL_POSITION_NED":
            upd = {"alt": -msg.z}
        elif t == "SYS_STATUS":
            upd = {"voltage": msg.voltage_battery / 1000.0 if msg.voltage_battery not in (0, 0xFFFF) else None,
                   "battery_pct": msg.battery_remaining if msg.battery_remaining >= 0 else None}
        elif t == "GPS_RAW_INT":
            upd = {"gps_fix": msg.fix_type, "gps_sats": msg.satellites_visible if msg.satellites_visible != 255 else None}
        elif t == "EXTENDED_SYS_STATE":
            upd = {"landed": {1: "tren dat", 2: "dang bay", 3: "cat canh", 4: "ha canh"}.get(msg.landed_state)}
        elif t == "STATUSTEXT":
            text = msg.text if isinstance(msg.text, str) else msg.text.decode("utf-8", "ignore")
            self.on_event("PX4: " + text.rstrip("\x00"))
        if upd:
            with self._st:
                self._state.update(upd)
