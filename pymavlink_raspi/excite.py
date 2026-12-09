"""
Kich thich chirp qua OFFBOARD de thu du lieu nhan dang vong rate (chuyen tu pi_offboard_chirp.py cua tac gia vao tram, dung chung Link).

Pi phat GOC dat (SET_ATTITUDE_TARGET): chirp cong vao goc roll HOAC pitch, truc kia giu 0, yaw giu nguyen; ga giu quanh ga treo do truoc khi
chuyen che do, co hieu chinh do cao nhe tu LOCAL_POSITION_NED. Bo dieu khien tu the cua PX4 van giu may bay.

PHAN CONG: PHI CONG arm, cat canh o Position, len do cao an toan roi TU GAT sang Offboard. Module nay KHONG arm, KHONG cat canh,
KHONG tu vao Offboard, KHONG ghi tham so. Ngoai setpoint chi gui: xin PX4 tro ve che do truoc do (xong hoac bi cat) va xin tan so ban tin.
Moi lan gat Offboard chay MOT truc; xong truc nay thi truc tiep theo trong hang doi cho lan gat sau. Gat cong tac de lay lai quyen bat cu luc nao.
Offboard khong giu vi tri: may bay co the troi ngang theo gio.

Chi phat setpoint (de PX4 cho phep vao Offboard) khi da san sang: dang treo on dinh o Altitude/Position, khong dao dong, dien ap pin hop ly,
cau hinh PX4 hop le. CAT khi: dao dong (RMS toc do goc), nghieng, toc do goc, lech do cao, troi ngang, mat vi tri, nguoi dung bam Dung.
Mat ATTITUDE/HEARTBEAT, disarm: ngung phat ngay, PX4 tu xu ly offboard loss (COM_OF_LOSS_T, COM_OBL_RC_ACT).

Che do thu tren mat dat (bench): da THAO CANH, may arm duoi dat; ga = 0, khong can vi tri; de thu vao/ra Offboard va cac lenh tra quyen.
"""
import collections
import json
import math
import os
import queue
import re
import threading
import time

from pymavlink import mavutil

M = mavutil.mavlink
MAIN = {1: "MANUAL", 2: "ALTCTL", 3: "POSCTL", 4: "AUTO", 5: "ACRO", 6: "OFFBOARD", 7: "STABILIZED"}
OFFBOARD = 6
HOVER_MODES = (2, 3)                       # Altitude, Position
BENCH_MODES = (1, 2, 3, 7)
ON_GROUND, IN_AIR = 1, 2
AXES = ("roll", "pitch")

HARD = {"amp_deg": 8.0, "f1": 20.0, "max_tilt": 30.0, "max_rate": 3.5, "max_osc": 1.5}
HZ_MIN, HZ_MAX = 50.0, 200.0
MIN_MAU_MOI_CHU_KY = 8                     # so goc dat moi chu ky o tan so cao nhat
MIN_DURATION_S = 35.0                      # doan Offboard phai con >= 30 s sau khi cat bien de qua cong du_dai>=30s
RETURN_TIMEOUT_S = 10.0                    # xin tro ve khong duoc thi ngung phat de PX4 tu failsafe (COM_OBL_RC_ACT)

PRESETS = {
    "an_toan": {"ten": "Thử an toàn (tới 4 Hz)", "amp_deg": 2.0, "f0": 0.3, "f1": 4.0, "duration": 40.0, "sweep": "log", "repeat": 2},
    "nhan_dang": {"ten": "Nhận dạng (tới 6 Hz)", "amp_deg": 2.0, "f0": 0.3, "f1": 6.0, "duration": 45.0, "sweep": "log", "repeat": 2},
    "tan_so_cao": {"ten": "Tần số cao (tới 15 Hz)", "amp_deg": 2.0, "f0": 1.0, "f1": 15.0, "duration": 60.0, "sweep": "lin", "repeat": 2},
}
CHIRP_KEYS = ("amp_deg", "f0", "f1", "duration", "sweep", "repeat")
DEFAULTS = {**{k: PRESETS["an_toan"][k] for k in CHIRP_KEYS},
            "max_tilt": 20.0, "max_rate": 2.0, "max_dz": 2.0, "max_xy": 10.0, "max_osc": 0.8, "ready_osc": 0.3, "bench": False}


def quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy, cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def chirp(t, T, f0, f1, kieu="log", lap=1, ramp=1.0):
    """sin quet f0->f1 ('log' hoac 'lin'), lap 'lap' luot trong tong T giay; moi luot co bao hinh tang/giam muot 'ramp' giay.
    Lap >= 2 de moi NUA log nhan dang deu phu ca dai tan."""
    Tl = T / lap
    tl = min(t - Tl * min(int(t / Tl), lap - 1), Tl)
    if kieu == "lin":
        ph = 2 * math.pi * (f0 * tl + 0.5 * (f1 - f0) * tl * tl / Tl)
        f = f0 + (f1 - f0) * tl / Tl
    else:
        r = f1 / f0
        ph = 2 * math.pi * f0 * Tl * (r ** (tl / Tl) - 1) / math.log(r)
        f = f0 * r ** (tl / Tl)
    env = min(1.0, tl / ramp, (Tl - tl) / ramp)
    return math.sin(ph) * max(0.0, env), f


def send_hz(cfg):
    """Tan so phat goc dat: 10 x f1, trong [50, 200] Hz."""
    return max(HZ_MIN, min(HZ_MAX, 10.0 * cfg["f1"]))


def validate(cfg):
    """Kiem tra cau hinh chirp; tra ve ban da chuan hoa (raise ValueError neu sai)."""
    c = dict(DEFAULTS)
    for k, v in cfg.items():
        if k not in DEFAULTS:
            continue
        if k == "sweep":
            if v not in ("log", "lin"):
                raise ValueError("sweep phai la log hoac lin")
            c[k] = v
        elif k == "bench":
            c[k] = bool(v)
        elif k == "repeat":
            c[k] = int(v)
        else:
            c[k] = float(v)
            if not math.isfinite(c[k]):
                raise ValueError(f"{k} khong hop le")
    for k, lim in HARD.items():
        if c[k] > lim:
            raise ValueError(f"{k} = {c[k]:g} vuot tran cung {lim:g}")
    if not (0.05 <= c["f0"] < c["f1"]):
        raise ValueError("Can 0,05 <= f0 < f1")
    if c["amp_deg"] <= 0 or c["max_osc"] <= 0 or c["ready_osc"] <= 0 or c["repeat"] < 1:
        raise ValueError("Bien do, nguong dao dong va so luot phai > 0")
    if c["duration"] / c["repeat"] < 10:
        raise ValueError("Moi luot quet phai >= 10 s (duration / repeat)")
    if not c["bench"] and c["duration"] < MIN_DURATION_S:
        raise ValueError(f"duration phai >= {MIN_DURATION_S:g} s de log qua cong du_dai>=30s")
    if send_hz(c) < MIN_MAU_MOI_CHU_KY * c["f1"]:
        raise ValueError(f"f1 {c['f1']:g} Hz can phat >= {MIN_MAU_MOI_CHU_KY * c['f1']:g} Hz, vuot {HZ_MAX:g} Hz")
    return c


def config_problems(params):
    """Kiem tra tham so PX4 lien quan Offboard / ghi log. Tra ve [(ten, thong bao, chan?)]. params rong -> chua doc."""
    out = []
    if not params:
        return [("", "Chưa đọc tham số PX4 (đọc khi đã disarm)", False)]
    v = params.get("MAV_FWDEXTSP")
    if v is not None and int(v) != 1:
        out.append(("MAV_FWDEXTSP", "phải = 1 để PX4 nhận setpoint ngoài", True))
    v = params.get("SDLOG_PROFILE")
    if v is not None and (int(v) & 24) != 24:
        out.append(("SDLOG_PROFILE", f"= {int(v)}: thiếu 'System identification' (8) hoặc 'High rate' (16), log không nhận dạng được", True))
    v = params.get("COM_OBL_RC_ACT")
    if v is not None and int(v) in (6, 7):
        out.append(("COM_OBL_RC_ACT", f"= {int(v)} (Terminate/Disarm) khi mất Offboard sẽ rơi máy bay; đặt 0 (Position)", True))
    elif v is not None and int(v) not in (0, 1):
        out.append(("COM_OBL_RC_ACT", f"= {int(v)}; khuyên 0 (Position) để mất Offboard thì máy giữ vị trí", False))
    v = params.get("COM_OF_LOSS_T")
    if v is not None and v > 2.0:
        out.append(("COM_OF_LOSS_T", f"= {v:g} s; khuyên <= 1 s", False))
    if params.get("BAT1_N_CELLS") in (None, 0):
        out.append(("BAT1_N_CELLS", "không rõ số cell: chỉ kiểm độ nhảy của điện áp", False))
    return out


def battery_problem(volts, n_cells):
    """volts: [(t, V)] trong 10 s gan nhat (SYS_STATUS). None = hop ly."""
    v = [x for _, x in volts]
    if len(v) < 3:
        return "chưa đủ mẫu điện áp pin (SYS_STATUS)"
    lo, hi, mean = min(v), max(v), sum(v) / len(v)
    if n_cells:
        vmin, vmax = n_cells * 3.0, n_cells * 4.35
        if lo < vmin or hi > vmax:
            return f"điện áp pin {lo:.1f}–{hi:.1f} V ngoài [{vmin:.1f}, {vmax:.1f}] V của pin {int(n_cells)}S: kiểm tra đo điện áp"
    if hi - lo > max(1.5, 0.06 * mean):
        return f"điện áp pin nhảy {lo:.1f}–{hi:.1f} V trong 10 s: đo điện áp không tin được"
    return None


class _Veh:
    """Trang thai may bay doc tu cac ban tin MAVLink (luong kich thich tu giu, khong dung chung voi Link)."""

    def __init__(self, link):
        self.link = link
        self.t = {}
        self.armed, self.main, self.sub, self.landed = False, 0, 0, None
        self.att = self.pos = None
        self.thr = collections.deque()             # (t, ga) cua che do phi cong (khong phai Offboard), 2 s
        self.volts = collections.deque()           # (t, V), 10 s
        self.rates = collections.deque()           # (t, p, q), 1 s

    def pump(self, q):
        while True:
            try:
                x = q.get_nowait()
            except queue.Empty:
                break
            now, k = time.monotonic(), x.get_type()
            if k == "HEARTBEAT":
                if x.get_srcComponent() != M.MAV_COMP_ID_AUTOPILOT1 or x.autopilot == M.MAV_AUTOPILOT_INVALID:
                    continue
                self.armed = bool(x.base_mode & M.MAV_MODE_FLAG_SAFETY_ARMED)
                self.main, self.sub = (x.custom_mode >> 16) & 0xFF, (x.custom_mode >> 24) & 0xFF
            elif x.get_srcSystem() != self.link.tsys:
                continue
            elif k == "EXTENDED_SYS_STATE":
                self.landed = x.landed_state
            elif k == "ATTITUDE":
                self.att = x
                self.rates.append((now, x.rollspeed, x.pitchspeed))
            elif k == "LOCAL_POSITION_NED":
                self.pos = x
            elif k == "ATTITUDE_TARGET":
                if self.main != OFFBOARD:
                    self.thr.append((now, x.thrust))
            elif k == "SYS_STATUS":
                if x.voltage_battery not in (0, 0xFFFF):
                    self.volts.append((now, x.voltage_battery / 1000.0))
            else:
                continue
            self.t[k] = now
        now = time.monotonic()                     # bo mau cu ca khi khong co mau moi (vd ga treo truoc mot lan Offboard)
        for dq, keep in ((self.thr, 2.0), (self.volts, 10.0), (self.rates, 1.0)):
            while dq and now - dq[0][0] > keep:
                dq.popleft()

    def age(self, k):
        return 1e9 if k not in self.t else time.monotonic() - self.t[k]

    def osc_rms(self):
        """RMS toc do goc roll/pitch trong 1 s gan nhat [rad/s] (lon nhat cua hai truc)."""
        if len(self.rates) < 10:
            return None
        n = len(self.rates)
        return max(math.sqrt(sum(r[i] ** 2 for r in self.rates) / n) for i in (1, 2))


class Exciter:
    LISTEN = ("HEARTBEAT", "ATTITUDE", "ATTITUDE_TARGET", "LOCAL_POSITION_NED", "SYS_STATUS", "EXTENDED_SYS_STATE")

    def __init__(self, link, out_dir, on_event, on_done=None, params_fn=None):
        self.link, self.out_dir = link, out_dir
        self.event = on_event
        self.on_done = on_done or (lambda res: None)
        self.params_fn = params_fn or (lambda: {})
        os.makedirs(out_dir, exist_ok=True)
        self._lock = threading.Lock()
        self.cfg = dict(DEFAULTS)
        self.queue = []                            # truc con cho, vd ["roll", "pitch"]
        self.phase = "tat"                         # tat | cho | chirp | tra
        self.problem = None
        self.live = {}                             # tien do de hien thi
        self.last = None                           # ket qua lan chay gan nhat
        self._thread = None
        self._stop = threading.Event()             # dung han: ngung phat ngay
        self._abort = threading.Event()            # nguoi dung bam Dung khi dang chirp: cat va tra quyen

    # ------------------------------------------------------------ dieu khien tu tram
    @property
    def active(self):
        return self._thread is not None and self._thread.is_alive()

    def start(self, axes, cfg):
        axes = [a for a in AXES if a in set(axes)]
        if not axes:
            raise ValueError("Chọn ít nhất một trục (roll, pitch)")
        c = validate(cfg)
        if not self.link.connected:
            raise RuntimeError("Mất kết nối PX4")
        with self._lock:
            if self.active:
                raise RuntimeError("Kích thích đang bật; bấm Dừng trước khi đổi cấu hình")
            self.cfg, self.queue = c, axes
            self._stop.clear()
            self._abort.clear()
            self.phase, self.problem, self.live = "cho", "đang khởi động", {}
            self._thread = threading.Thread(target=self._run, name="excite", daemon=True)
            self._thread.start()
        self.event(f"Bat kich thich {'(THU TREN MAT DAT) ' if c['bench'] else ''}truc {axes}: "
                   f"{c['amp_deg']:g} do, {c['f0']:g}-{c['f1']:g} Hz {c['sweep']}, {c['duration']:g} s x{c['repeat']}, phat {send_hz(c):g} Hz")

    def stop(self, why="nguoi dung"):
        """Dang chirp: cat va xin tro ve (van giu thang bang). Dang cho hoac dang tra quyen: ngung phat ngay."""
        if not self.active:
            return "Kích thích đang tắt"
        if self.phase == "chirp" and not self._abort.is_set():
            self._abort.set()
            return "Đang cắt chirp và xin trở về chế độ trước"
        self._stop.set()
        self.event(f"Ngung phat setpoint ({why})")
        return "Đã ngừng phát setpoint"

    def snapshot(self):
        with self._lock:
            return {"active": self.active, "phase": self.phase, "problem": self.problem, "queue": list(self.queue),
                    "cfg": dict(self.cfg), "send_hz": send_hz(self.cfg), "live": dict(self.live), "last": self.last,
                    "presets": PRESETS, "config": [{"name": n, "msg": m, "block": b} for n, m, b in config_problems(self.params_fn())]}

    # ------------------------------------------------------------ gui lenh
    def _send_attitude(self, q, thrust):
        # type_mask 7: bo qua 3 toc do goc, dung quaternion va thrust
        self.link.send("set_attitude_target", int(time.monotonic() * 1e3) & 0xFFFFFFFF, self.link.tsys, self.link.tcomp,
                       7, q, 0.0, 0.0, 0.0, float(thrust))

    def _command(self, cmd, *p):
        p = list(p) + [0] * (7 - len(p))
        self.link.send("command_long", self.link.tsys, self.link.tcomp, cmd, 0, *p)

    def _request_streams(self):
        for mid, hz in ((M.MAVLINK_MSG_ID_ATTITUDE, 100), (M.MAVLINK_MSG_ID_ATTITUDE_TARGET, 20),
                        (M.MAVLINK_MSG_ID_LOCAL_POSITION_NED, 20), (M.MAVLINK_MSG_ID_EXTENDED_SYS_STATE, 5),
                        (M.MAVLINK_MSG_ID_SYS_STATUS, 2)):
            self._command(M.MAV_CMD_SET_MESSAGE_INTERVAL, mid, 1e6 / hz)

    def _set_mode(self, main, sub=0):
        self._command(M.MAV_CMD_DO_SET_MODE, M.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED, main, sub)

    # ------------------------------------------------------------ dieu kien san sang
    def _ready_problem(self, v, c):
        """Ly do chua cho phep vao Offboard (None = san sang)."""
        if v.age("HEARTBEAT") > 2:
            return "chưa có HEARTBEAT"
        blocks = [f"{n}: {m}" for n, m, b in config_problems(self.params_fn()) if b]
        if blocks:
            return "cấu hình PX4 chưa đúng — " + "; ".join(blocks)
        if not v.armed:
            return "chưa arm"
        if v.att is None or v.age("ATTITUDE") > 0.3:
            return "không có ATTITUDE"
        if c["bench"]:
            if v.landed != ON_GROUND:
                return "thử trên mặt đất: máy phải đang ở dưới đất (đã tháo cánh)"
            if v.main not in BENCH_MODES:
                return f"chế độ {MAIN.get(v.main, v.main)} (cần Manual/Stabilized/Altitude/Position)"
            return None
        if v.landed != IN_AIR:
            return "chưa ở trên không"
        if v.pos is None or v.age("LOCAL_POSITION_NED") > 1.0:
            return "không có LOCAL_POSITION_NED"
        if v.main not in HOVER_MODES:
            return f"chế độ {MAIN.get(v.main, v.main)} (cần Altitude hoặc Position)"
        osc = v.osc_rms()
        if osc is None:
            return "chưa đủ mẫu tốc độ góc"
        if osc > c["ready_osc"]:
            return (f"máy đang dao động: RMS tốc độ góc {math.degrees(osc):.0f} °/s > {math.degrees(c['ready_osc']):.0f} °/s "
                    "(sửa gains/bộ lọc trước khi kích thích)")
        bat = battery_problem(v.volts, self.params_fn().get("BAT1_N_CELLS"))
        if bat:
            return bat
        th = [x for _, x in v.thr]
        if len(th) < 20:
            return "chưa đủ mẫu ga treo (ATTITUDE_TARGET)"
        mean = sum(th) / len(th)
        if not 0.05 <= mean <= 0.75:
            return f"ga treo {mean:.2f} ngoài [0.05, 0.75]"
        if max(th) - min(th) > 0.25 * mean:
            return "ga đang thay đổi (treo ổn định vài giây)"
        if abs(v.pos.vz) > 0.3 or max(abs(v.att.roll), abs(v.att.pitch)) > math.radians(8):
            return "máy bay chưa treo ổn định"
        return None

    # ------------------------------------------------------------ luong chinh
    def _run(self):
        try:
            with self.link.listen(*self.LISTEN) as q:
                v = _Veh(self.link)
                while self.queue and not self._stop.is_set():
                    res = self._one_axis(v, q, self.queue[0])
                    with self._lock:
                        self.last = res
                    self.on_done(res)
                    if res["ket_qua"] != "hoan_tat":
                        break
                    with self._lock:
                        self.queue.pop(0)
                    self._abort.clear()
        except Exception as e:
            self.event(f"LOI kich thich: {e!r} - ngung phat")
        finally:
            with self._lock:
                self.phase, self.live = "tat", {}
                self.problem = None

    def _one_axis(self, v, q, axis):
        c = self.cfg
        hz = send_hz(c)
        period = 1.0 / hz
        stamp = time.strftime("%Y%m%d_%H%M%S")
        path = os.path.join(self.out_dir, f"chirp_{axis}_{stamp}{'_mat_dat' if c['bench'] else ''}.jsonl")
        log = open(path, "w")

        def ev(name, **kw):
            log.write(json.dumps({"unix": time.time(), "su_kien": name, **kw}) + "\n")
            log.flush()
            self.event(f"[chirp {axis}] {name} " + " ".join(f"{k}={x}" for k, x in kw.items()))

        ev("cho", **{k: c[k] for k in CHIRP_KEYS + ("bench",)}, hz=hz)
        with self._lock:
            self.phase, self.problem = "cho", "đang chờ dữ liệu"
        now = time.monotonic()
        next_t, last_req, last_live = now, 0.0, 0.0
        phase, last_problem = "cho", "?"
        hold = None                                   # (yaw0, z0, x0, y0, ga treo, che do truoc)
        t0 = t_back = t_tra = 0.0
        result, te, osc = "chua_chay", 0.0, 0.0
        rates = collections.deque()                   # (t, toc do goc truc kich thich) 0,5 s de phat hien dao dong
        sent = []
        try:
            while True:
                now = time.monotonic()
                if now < next_t:
                    time.sleep(max(0.0, min(0.001, next_t - now)))
                    v.pump(q)
                    continue
                next_t = now + period if now - next_t > period else next_t + period
                v.pump(q)
                if self._stop.is_set():
                    result = "cat: nguoi dung ngung phat" if phase != "cho" else "huy"
                    ev("ngung_phat", pha=phase)
                    break
                if now - last_req > 5.0 and phase == "cho":
                    self._request_streams()
                    last_req = now

                if phase == "cho":
                    if v.main == OFFBOARD and v.armed:
                        if hold is None:
                            continue          # vao Offboard khi Pi chua phat: PX4 tu choi hoac failsafe offboard loss
                        phase, t0 = "chirp", now
                        with self._lock:
                            self.phase, self.problem = "chirp", None
                        ev("vao_offboard", ga_treo=round(hold[4], 3), che_do_truoc=MAIN.get(hold[5][0]))
                    else:
                        prob = self._ready_problem(v, c)
                        kind = None if prob is None else re.sub(r"[-+]?\d[\d.,–]*", "#", prob)   # chi ghi nhat ky khi LOAI ly do doi
                        if kind != last_problem:
                            ev("trang_thai", san_sang=prob is None, ly_do=prob or "hay gat sang Offboard")
                            last_problem = kind
                        with self._lock:
                            self.problem = prob
                        if prob is None:
                            if c["bench"]:
                                pz = (v.pos.z, v.pos.x, v.pos.y) if v.pos is not None else (0.0, 0.0, 0.0)
                                hold = (v.att.yaw, pz[0], pz[1], pz[2], 0.0, (v.main, v.sub))
                            else:
                                th = [x for _, x in v.thr]
                                hold = (v.att.yaw, v.pos.z, v.pos.x, v.pos.y, sum(th) / len(th), (v.main, v.sub))
                            self._send_attitude(quat(0, 0, hold[0]), hold[4])     # phat giu thang bang de PX4 cho vao Offboard
                        else:
                            hold = None
                        continue

                yaw0, z0, x0, y0, th0, prev = hold
                if v.main != OFFBOARD:
                    ev("roi_offboard", che_do=MAIN.get(v.main, v.main))
                    result = "hoan_tat" if result == "xong_chirp" else (result if result.startswith("cat") else "phi_cong_lay_lai")
                    break
                if not v.armed:
                    ev("disarm")
                    result = "cat: disarm"
                    break
                if v.age("ATTITUDE") > 0.3 or v.age("HEARTBEAT") > 2.0:
                    ev("mat_du_lieu_ngung_phat")                   # PX4 tu xu ly offboard loss
                    result = "cat: mat du lieu"
                    break
                roll = pitch = 0.0
                if phase == "chirp":
                    te = now - t0
                    why = None
                    rates.append((now, v.att.rollspeed if axis == "roll" else v.att.pitchspeed))
                    while rates and now - rates[0][0] > 0.5:
                        rates.popleft()
                    osc = math.sqrt(sum(r * r for _, r in rates) / len(rates)) if te > 0.6 else 0.0
                    have_pos = v.pos is not None and v.age("LOCAL_POSITION_NED") <= 1.0
                    if self._abort.is_set():
                        why = "nguoi_dung_dung"
                    elif osc > c["max_osc"]:
                        why = "dao_dong"
                    elif max(abs(v.att.roll), abs(v.att.pitch)) > math.radians(c["max_tilt"]):
                        why = "nghieng"
                    elif max(abs(v.att.rollspeed), abs(v.att.pitchspeed), abs(v.att.yawspeed)) > c["max_rate"]:
                        why = "toc_do_goc"
                    elif c["bench"] and v.landed != ON_GROUND:
                        why = "thu_mat_dat_nhung_khong_o_duoi_dat"
                    elif not c["bench"] and not have_pos:
                        why = "mat_vi_tri"
                    elif not c["bench"] and abs(v.pos.z - z0) > c["max_dz"]:
                        why = "lech_do_cao"
                    elif not c["bench"] and math.hypot(v.pos.x - x0, v.pos.y - y0) > c["max_xy"]:
                        why = "troi_ngang"
                    if why:
                        phase, t_back, t_tra, result = "tra", 0.0, now, f"cat: {why}"
                        ev("CAT", ly_do=why, t=round(te, 1))
                    elif te >= c["duration"]:
                        phase, t_back, t_tra, result = "tra", 0.0, now, "xong_chirp"
                        ev("xong_chirp")
                    else:
                        s, f = chirp(te, c["duration"], c["f0"], c["f1"], c["sweep"], c["repeat"])
                        sent.append(now)
                        ang = math.radians(c["amp_deg"]) * s
                        roll, pitch = (ang, 0.0) if axis == "roll" else (0.0, ang)
                        log.write(json.dumps({"te": round(te, 4), "f": round(f, 3), "goc_rad": ang, "do": [v.att.roll, v.att.pitch],
                                              "osc": round(osc, 3), "z_lech": (v.pos.z - z0) if have_pos else None}) + "\n")
                        if now - last_live > 0.2:
                            with self._lock:
                                self.live = {"axis": axis, "te": round(te, 1), "T": c["duration"], "f": round(f, 2), "osc_dps": round(math.degrees(osc), 1)}
                            last_live = now
                    if phase == "tra":
                        with self._lock:
                            self.phase = "tra"
                            self.live = {"axis": axis, "result": result}
                # ga: ga treo + hieu chinh do cao nhe (NED: z lon hon = thap hon), gioi han +-30 % ga treo
                if c["bench"] or v.pos is None:
                    thrust = th0
                else:
                    corr = th0 * (0.10 * (v.pos.z - z0) + 0.15 * v.pos.vz)
                    thrust = th0 + max(-0.3 * th0, min(0.3 * th0, corr))
                self._send_attitude(quat(roll, pitch, yaw0), thrust)
                if phase == "tra":
                    if now - t_tra > RETURN_TIMEOUT_S:
                        ev("tra_quyen_qua_lau_ngung_phat")          # PX4 failsafe offboard loss -> COM_OBL_RC_ACT
                        result = result if result.startswith("cat") else "cat: khong tro ve duoc"
                        break
                    if now - t_back > 1.0:
                        self._set_mode(*prev)                      # xin tro ve che do truoc; van giu thang bang toi khi roi Offboard
                        ev("xin_tro_ve", che_do=MAIN.get(prev[0]))
                        t_back = now
        finally:
            info = {}
            if len(sent) > 10:
                d = sorted(b - a for a, b in zip(sent[:-1], sent[1:]))
                info = {"hz_dat": hz, "hz_do": round((len(sent) - 1) / (sent[-1] - sent[0]), 1), "dt_ms_p50": round(d[len(d) // 2] * 1e3, 2),
                        "dt_ms_p99": round(d[int(0.99 * (len(d) - 1))] * 1e3, 2), "dt_ms_max": round(d[-1] * 1e3, 2)}
                ev("nhip_phat", **info)
            ev("ket_thuc", ket_qua=result)
            log.close()
        return {"axis": axis, "ket_qua": result, "bench": c["bench"], "time": time.strftime("%H:%M:%S"), "te_s": round(te, 1),
                "T": c["duration"], "f1": c["f1"], "file": os.path.basename(path), "nhip_phat": info}
