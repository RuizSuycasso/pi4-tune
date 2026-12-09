"""
Dieu phoi quy trinh tren Pi:
  phi cong cat canh (Position) -> bat kich thich tren web -> phi cong gat Offboard -> Pi chirp 1 truc -> Pi xin tro ve Position
  -> (lap lai cho truc con lai) -> ha canh, disarm -> Pi tai ULog -> pi_tune.py --offboard -> nguoi dung xac nhan ghi gains tung truc.

Viec dung den PX4 ngoai kich thich (tai log, doc/ghi tham so) chi chay khi da disarm va moi luc chi co mot viec.
Kich thich (excite.py) chi phat setpoint khi may bay dang treo on dinh tren khong va phi cong tu gat sang Offboard.
"""
import collections
import json
import os
import threading
import time

import excite
import gains
import log_download as logdl
import tuner

PHASES = {
    "cho_ket_noi": "Chờ kết nối PX4",
    "san_sang": "Sẵn sàng (đã disarm)",
    "dang_bay": "Đang bay – chỉ theo dõi",
    "cho_offboard": "Kích thích: chờ điều kiện / chờ gạt Offboard",
    "kich_thich": "Đang kích thích chirp (Offboard)",
    "tra_quyen": "Kích thích xong – đang xin trở về chế độ trước",
    "tai_log": "Đang tải ULog từ PX4",
    "dang_tinh": "Đang nhận dạng + tối ưu PID",
    "cho_xac_nhan": "Có đề xuất – chờ xác nhận ghi gains",
}
EXC_PHASE = {"cho": "cho_offboard", "chirp": "kich_thich", "tra": "tra_quyen"}
POST_DISARM_DELAY_S = 5.0          # cho logger cua PX4 dong file sau khi disarm
AXIS_ID = {"roll": 0, "pitch": 1}


class Station:
    def __init__(self, link, data_dir, tune_script=None):
        self.link = link
        self.data_dir = os.path.abspath(data_dir)
        self.logs_dir = os.path.join(self.data_dir, "logs")
        self.out_dir = os.path.join(self.data_dir, "out")
        self.backup_dir = os.path.join(self.data_dir, "backups")
        self.chirp_dir = os.path.join(self.data_dir, "chirp")
        for d in (self.logs_dir, self.out_dir, self.backup_dir, self.chirp_dir):
            os.makedirs(d, exist_ok=True)
        self.tune_script = tuner.find_tune_script(tune_script)
        self.auto, self.axes = True, [0, 1]
        self._lock = threading.RLock()
        self._events = collections.deque(maxlen=300)
        self._seq = 0
        self._job = None                     # ten viec dang chay (chi khi disarm)
        self._cancel = threading.Event()
        self._proc = {}
        self._progress = None
        self._known = None                   # {(time_utc, size)} cac log da co truoc chuyen bay
        self._fc_logs = None
        self._fc_gains = None
        self._fc_params = None
        self._retry_at = 0.0
        self._armed_at = None
        self._last_flight_s = None
        self._flight_chirps = []             # ket qua kich thich trong chuyen bay hien tai / gan nhat
        self._results = self._load_results()
        self.exciter = excite.Exciter(link, self.chirp_dir, self.event, self._on_chirp_done, lambda: self._fc_params or {})
        link.on_event, link.on_arm_change = self.event, self._on_arm_change
        if not self.tune_script:
            self.event("CANH BAO: khong tim thay tune/pi_tune.py (dung --tune-script)")

    def start(self):
        self.link.start()
        threading.Thread(target=self._tick, name="station-tick", daemon=True).start()

    # ------------------------------------------------------------ nhat ky + trang thai
    def event(self, text):
        with self._lock:
            self._seq += 1
            self._events.append({"n": self._seq, "t": time.strftime("%H:%M:%S"), "text": str(text)})
        try:                                                     # nhat ky ra man hinh khong bao gio duoc lam chet luong goi
            print(f"[{time.strftime('%H:%M:%S')}] {text}", flush=True)
        except Exception:
            pass

    def state(self):
        link = self.link.snapshot()
        exc = self.exciter.snapshot()
        with self._lock:
            if not link["connected"]:
                phase = "cho_ket_noi"
            elif exc["active"] and exc["phase"] in EXC_PHASE:
                phase = EXC_PHASE[exc["phase"]]
            elif link["armed"]:
                phase = "dang_bay"
            elif self._job in ("tai_log", "dang_tinh"):
                phase = self._job
            elif self._results and any(r["verdict"] == "de_xuat" and not r.get("da_ghi") for r in self._results["axes"].values()):
                phase = "cho_xac_nhan"
            else:
                phase = "san_sang"
            return {
                "link": link, "phase": phase, "phase_text": PHASES[phase], "job": self._job,
                "progress": self._progress, "auto": self.auto, "axes": self.axes,
                "flight_s": round(time.monotonic() - self._armed_at, 0) if self._armed_at else None,
                "last_flight_s": self._last_flight_s, "exciter": exc, "flight_chirps": list(self._flight_chirps),
                "fc_logs": self._fc_logs, "fc_gains": self._fc_gains, "fc_params": self._fc_params, "results": self._results,
                "local_logs": self._local_logs(), "backups": gains.list_backups(self.backup_dir),
                "tune_script": self.tune_script, "events": list(self._events)[-120:],
            }

    def _local_logs(self):
        out = []
        for n in sorted(os.listdir(self.logs_dir), reverse=True):
            if n.endswith(".ulg"):
                out.append({"name": n, "size": os.path.getsize(os.path.join(self.logs_dir, n))})
        return out[:30]

    def _load_results(self):
        try:
            with open(os.path.join(self.data_dir, "last_result.json")) as f:
                return json.load(f)
        except Exception:
            return None

    def _save_results(self):
        with open(os.path.join(self.data_dir, "last_result.json"), "w") as f:
            json.dump(self._results, f, indent=1)

    # ------------------------------------------------------------ su kien arm / disarm / kich thich
    def _on_arm_change(self, armed):                             # goi tu luong doc MAVLink: khong duoc chan
        if armed:
            self._armed_at = time.monotonic()
            with self._lock:
                self._flight_chirps = []
            self.event("UAV da ARM - Pi khong tai log / ghi tham so khi dang bay")
            if self._job == "tai_log":
                self._cancel.set()
            return
        dur = time.monotonic() - self._armed_at if self._armed_at else 0.0
        self._armed_at, self._last_flight_s = None, round(dur, 0)
        self.event(f"UAV da DISARM sau {dur:.0f} s")
        if self.exciter.active:
            self.exciter.stop("disarm")
        with self._lock:
            axes = sorted({AXIS_ID[c["axis"]] for c in self._flight_chirps if c["ket_qua"] == "hoan_tat" and not c["bench"]})
        if not axes:
            if self._flight_chirps:
                self.event("Khong co truc nao kich thich tron ven: khong tu dong tai log")
            return
        if not self.auto:
            self.event(f"Co kich thich tron ven truc {[tuner.AXES[a] for a in axes]}; tu dong dang tat - bam 'Tai log moi nhat & tinh'")
            return
        threading.Timer(POST_DISARM_DELAY_S, self._auto_pipeline, args=(axes,)).start()

    def _on_chirp_done(self, res):
        with self._lock:
            self._flight_chirps.append(res)
        ok = res["ket_qua"] == "hoan_tat"
        self.event(f"Kich thich {res['axis'].upper()}: {res['ket_qua']}" + (" (thu tren mat dat)" if res["bench"] else "") +
                   ("" if ok else " - kich thich tat; bat lai tren web neu muon thu tiep"))

    def _auto_pipeline(self, axes):
        try:
            self._start("tai_log", lambda: self._pipeline(None, axes))
        except Exception as e:
            self.event(f"Khong tu dong chay duoc: {e}")

    # ------------------------------------------------------------ khung chay viec
    def _start(self, name, fn):
        with self._lock:
            if self._job:
                raise RuntimeError(f"Dang ban: {self._job}")
            self._job = name
            self._cancel.clear()

        def run():
            try:
                fn()
            except logdl.Cancelled:
                self.event("Da huy")
            except Exception as e:
                self.event(f"LOI ({name}): {e}")
            finally:
                with self._lock:
                    self._job, self._progress = None, None
        threading.Thread(target=run, name="job-" + name, daemon=True).start()

    def _tick(self):
        """Khi vua co ket noi va da disarm: chup danh sach log + doc gains/tham so hien tai."""
        while True:
            time.sleep(1.0)
            need = self._known is None or self._fc_gains is None
            if need and self.link.connected and not self.link.armed and not self._job and time.monotonic() >= self._retry_at:
                self._retry_at = time.monotonic() + 15.0
                try:
                    self._start("khoi_tao", self._init_fc)
                except Exception:
                    pass

    def _init_fc(self):
        if self._fc_gains is None:
            self._refresh_gains()
        if self._known is None:
            self._refresh_logs()

    def _refresh_gains(self):
        self.link.require_ready()
        self._fc_gains = gains.read_all(self.link)
        self._fc_params = gains.read_extra(self.link)
        for n, m, block in excite.config_problems(self._fc_params):
            if n:
                self.event(f"{'CHAN KICH THICH' if block else 'Luu y'}: {n} {m}")

    def _refresh_logs(self):
        self.link.require_ready()
        entries = logdl.list_logs(self.link)
        self._fc_logs = entries
        self._known = {(e["time_utc"], e["size"]) for e in entries}
        self.event(f"The SD cua PX4 co {len(entries)} log")
        return entries

    # ------------------------------------------------------------ tai log + tinh
    def _pipeline(self, log_id, axes=None):
        self.link.require_ready()
        known = self._known
        entries = logdl.list_logs(self.link)
        self._fc_logs = entries
        if log_id is None:
            entry = logdl.pick_new(entries, known)
        else:
            entry = next((e for e in entries if e["id"] == log_id), None)
        if entry is None:
            raise RuntimeError("Khong co log nao tren the SD cua PX4")
        path = os.path.join(self.logs_dir, logdl.local_name(entry))
        if os.path.isfile(path) and os.path.getsize(path) == entry["size"]:
            self.event(f"Log {entry['id']} da co san tren Pi")
        else:
            self.event(f"Tai log {entry['id']} ({entry['size'] / 1e6:.1f} MB)...")
            t0 = time.monotonic()

            def prog(done, total):
                el = max(time.monotonic() - t0, 1e-3)
                rate = done / el
                self._progress = {"done": done, "total": total, "kbps": round(rate / 1e3, 1),
                                  "eta_s": round((total - done) / rate) if rate > 0 else None}
            logdl.download(self.link, entry, path, progress=prog, cancel=self._cancel)
            self.event(f"Tai xong {os.path.basename(path)} trong {time.monotonic() - t0:.0f} s")
        self._known = {(e["time_utc"], e["size"]) for e in entries}
        self._tune(path, axes)

    def _tune(self, path, axes=None):
        if not self.tune_script:
            raise RuntimeError("Khong tim thay tune/pi_tune.py")
        with self._lock:
            self._job, self._progress = "dang_tinh", None
            axes = sorted(axes or self.axes)
        tag = os.path.splitext(os.path.basename(path))[0]
        out = os.path.join(self.out_dir, tag)
        self.event(f"Chay pi_tune.py --offboard tren {os.path.basename(path)}, truc {[tuner.AXES[a] for a in axes]}")
        t0 = time.monotonic()
        tail = collections.deque(maxlen=3)

        def on_line(line):
            tail.append(line)
            self.event("tune| " + line)
        rc = tuner.run_tune(self.tune_script, path, axes, out, True, on_line, self._proc)
        if self._cancel.is_set():
            raise logdl.Cancelled()
        if rc != 0:
            raise RuntimeError(f"pi_tune.py thoat voi ma {rc}: {' / '.join(tail)}")
        res, summary = tuner.read_results(out, path, axes)
        with self._lock:
            self._results = {"log": os.path.basename(path), "time": time.strftime("%Y-%m-%d %H:%M:%S"),
                             "seconds": round(time.monotonic() - t0, 1), "axes": res, "summary": summary}
            self._save_results()
        n = sum(r["verdict"] == "de_xuat" for r in res.values())
        self.event(f"Tinh xong sau {time.monotonic() - t0:.0f} s: {n}/{len(res)} truc co de xuat")

    # ------------------------------------------------------------ lenh tu giao dien
    def action(self, req):
        a = req.get("action")
        if a == "set_options":
            with self._lock:
                if "auto" in req:
                    self.auto = bool(req["auto"])
                if "axes" in req:
                    axes = sorted({int(x) for x in req["axes"]})
                    if not axes or any(x not in (0, 1) for x in axes):
                        raise ValueError("Phai chon it nhat mot truc (0 roll, 1 pitch)")
                    self.axes = axes
            return "Da luu tuy chon"
        # kich thich: duoc phep khi dang bay (day la luc duy nhat no co tac dung)
        if a == "excite_start":
            self.exciter.start(req.get("axes") or [], req.get("cfg") or {})
            return "Đã bật kích thích: chờ đủ điều kiện rồi phi công gạt Offboard"
        if a == "excite_stop":
            return self.exciter.stop()
        if a == "cancel":
            self._cancel.set()
            proc = self._proc.get("proc")
            if self._job == "dang_tinh" and proc is not None and proc.poll() is None:
                proc.terminate()
            return "Da gui yeu cau huy"
        if a == "tune_local":
            name = os.path.basename(str(req.get("name", "")))
            path = os.path.join(self.logs_dir, name)
            if not name.endswith(".ulg") or not os.path.isfile(path):
                raise ValueError("Khong co file log nay tren Pi")
            self._start("dang_tinh", lambda: self._tune(path))
            return "Bat dau tinh"
        # cac lenh con lai deu dung den PX4 va chi chay khi da disarm
        self.link.require_ready()
        if self.exciter.active:
            raise RuntimeError("Kích thích đang bật: bấm Dừng trước")
        if a == "refresh_logs":
            self._start("khoi_tao", self._refresh_logs)
            return "Dang doc danh sach log"
        if a == "refresh_gains":
            self._start("khoi_tao", self._refresh_gains)
            return "Dang doc gains va tham so"
        if a == "fetch_and_tune":
            log_id = req.get("id")
            log_id = None if log_id is None else int(log_id)
            self._start("tai_log", lambda: self._pipeline(log_id))
            return "Bat dau tai log"
        if a == "apply":
            name = str(req.get("axis", "")).upper()
            if name not in gains.AXES:
                raise ValueError("Truc khong hop le")
            with self._lock:
                row = (self._results or {}).get("axes", {}).get(name)
                if not row or row["verdict"] != "de_xuat" or not row.get("gains"):
                    raise ValueError(f"Truc {name} khong co de xuat qua cac cong bat buoc")
                log = self._results["log"]
            self._start("ghi_gains", lambda: self._apply(name, row, log))
            return f"Dang ghi gains {name}"
        if a == "rollback":
            name = os.path.basename(str(req.get("file", "")))
            path = os.path.join(self.backup_dir, name)
            if not os.path.isfile(path):
                raise ValueError("Khong co file sao luu nay")
            self._start("ghi_gains", lambda: self._rollback(path))
            return "Dang hoan nguyen"
        raise ValueError(f"Lenh khong ro: {a}")

    def _apply(self, name, row, log):
        ax = gains.AXES.index(name)
        path = gains.apply_axis(self.link, ax, row["gains"], row["baseline"], self.backup_dir, source=log)
        with self._lock:
            row["da_ghi"] = True
            self._save_results()
        self.event(f"DA GHI gains {name}: {[round(v, 5) for v in row['gains']]} (gains cu luu o {os.path.basename(path)})")
        self._refresh_gains()

    def _rollback(self, path):
        rec = gains.rollback(self.link, path)
        with self._lock:
            row = (self._results or {}).get("axes", {}).get(rec["axis"])
            if row and row.get("da_ghi"):
                row["da_ghi"] = False
                self._save_results()
        self.event(f"DA HOAN NGUYEN gains {rec['axis']}: {rec['truoc']}")
        self._refresh_gains()
