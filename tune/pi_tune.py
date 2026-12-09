"""
Nhan dang vong rate tu ULog + de xuat gains PID (ES), co cong an toan. Chay tren Raspberry Pi 4 (tram goi tu dong) hoac tay.
CHI DE XUAT: khong ket noi PX4, khong ap gains. Ket qua ghi trong thu muc --out:
  proposal_<log>_axis<N>.json   bao cao day du (cong, mo hinh, Ms, chi phi)
  proposal_<log>_axis<N>.txt    gains de xuat + gains hien tai (de hoan nguyen), khi co de xuat
  summary.txt                   bang tong hop moi truc

Hai loai log:
  --offboard   log co kich thich chirp do tram phat qua Offboard (duong chinh). Nhan dang mien tan so (freq_id.py) voi bien cong cu
               la goc dat; cac cong nhan dang tan so va tinh hop ly cua mo hinh la BAT BUOC.
  (mac dinh)   log bay tay co vehicle_torque_setpoint, bien cong cu la can phi cong. Chi "du_dai>=30s" bat buoc, cong khac la canh bao.
--strict: bat buoc HET cac cong.

He so MC_*RATE_K: PX4 nhan K vao P, I, D. Mo phong dung gains HIEU DUNG (K x P/I/D); gains de xuat ghi ra la gia tri tham so
P/I/D (da chia lai cho K) de ghi thang vao PX4 voi K giu nguyen.

Vi du:
  python3 pi_tune.py --ulog flight.ulg --axis 0 1 --offboard     # log kich thich chirp (roll, pitch)
  python3 pi_tune.py --ulog flight.ulg --axis 0 1                # log bay tay co torque setpoint
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import px4_hybrid_bo_tune as P  # noqa: E402

AXES = ("ROLL", "PITCH", "YAW")
FILTER_PARAMS = ("IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF")
INT_LIM = {"ROLL": "MC_RR_INT_LIM", "PITCH": "MC_PR_INT_LIM", "YAW": "MC_YR_INT_LIM"}
NAV_OFFBOARD = 14
MS_HARD_CAP = 2.5
# cong cua run() ve tinh hop ly vat ly cua mo hinh: bat buoc voi log offboard (baseline da bay on dinh ma mo hinh noi khong on dinh -> mo hinh sai)
MODEL_HARD = ("dau_he_so_b>0", "b_khong_trieu_tieu", "khop_baseline_da_bay")


def log_info(path):
    """(co torque setpoint?, gains [truc] -> (P, I, D), tham so PX4 lien quan) tu tham so dau log."""
    from pyulog import ULog
    ul = ULog(path, message_name_filter_list=["vehicle_torque_setpoint"])
    has_tq = any(d.name == "vehicle_torque_setpoint" for d in ul.data_list)
    par = ul.initial_parameters
    gains = {a: [par.get(f"MC_{a}RATE_{k}") for k in "PID"] for a in AXES}
    names = FILTER_PARAMS + tuple(f"MC_{a}RATE_K" for a in AXES) + tuple(INT_LIM.values())
    return has_tq, gains, {n: par.get(n) for n in names}


def load_offboard(path, axis, trim_s=1.0):
    """Log kich thich chirp qua Offboard: lay doan OFFBOARD (nav_state 14) co kich thich goc lon nhat tren truc nay.
    z = goc DAT (vehicle_attitude_setpoint.q_d, ngoai sinh vi do Pi phat), u = torque setpoint, w = gyro; luoi deu, chi ha mau."""
    import numpy as np
    from pyulog import ULog
    if axis not in (0, 1):
        raise ValueError("--offboard chi ho tro roll (0) va pitch (1)")
    ds = {}
    for d in ULog(path).data_list:
        ds.setdefault(d.name, d.data)
    vs, sp = ds["vehicle_status"], ds["vehicle_attitude_setpoint"]
    ts, nav = vs["timestamp"] * 1e-6, vs["nav_state"]
    edges = np.flatnonzero(np.diff((nav == NAV_OFFBOARD).astype(int)))
    starts = [ts[i + 1] for i in edges if nav[i + 1] == NAV_OFFBOARD]
    ends = [ts[i + 1] for i in edges if nav[i] == NAV_OFFBOARD]
    if nav[0] == NAV_OFFBOARD:
        starts.insert(0, ts[0])
    if len(ends) < len(starts):
        ends.append(ds["vehicle_angular_velocity"]["timestamp"][-1] * 1e-6)
    q = [sp[f"q_d[{i}]"] for i in range(4)]
    ang = (np.arctan2(2 * (q[0] * q[1] + q[2] * q[3]), 1 - 2 * (q[1] ** 2 + q[2] ** 2)) if axis == 0
           else np.arcsin(np.clip(2 * (q[0] * q[2] - q[3] * q[1]), -1, 1)))
    tsp = sp["timestamp"] * 1e-6
    cands = []
    for a, b in zip(starts, ends):
        m = (tsp > a + trim_s) & (tsp < b - trim_s)
        if m.sum() > 100:
            cands.append((float(np.std(ang[m])), a + trim_s, b - trim_s))
    if not cands or max(cands)[0] < np.radians(0.3):
        raise ValueError("Khong co doan OFFBOARD nao co kich thich tren truc nay")
    exc, t0, t1 = max(cands)
    dt_sp = float(np.median(np.diff(tsp[(tsp > t0) & (tsp < t1)])))
    if dt_sp > 0.0101:
        print(f"CANH BAO: vehicle_attitude_setpoint chi ghi moi {dt_sp*1e3:.0f} ms (~{1/dt_sp:.0f} Hz): khong tin duoc nhan dang tren ~{0.25/dt_sp:.0f} Hz. "
              "Dat SDLOG_PROFILE co bit 'high rate' (vd 25) roi bay lai.")
    g, tq = ds["vehicle_angular_velocity"], ds["vehicle_torque_setpoint"]
    tg = g["timestamp"] * 1e-6
    m = (tg >= t0) & (tg <= t1)
    dg = np.diff(tg[m])
    dt0 = float(np.median(dg))
    mult = 1 if np.mean(dg > 1.5 * dt0) < 0.02 else 2
    dt = dt0 * mult
    t = np.arange(t0, t1, dt)
    w = np.interp(t, tg, g[f"xyz[{axis}]"])
    u = np.interp(t, tq["timestamp"] * 1e-6, tq[f"xyz[{axis}]"])
    z = np.interp(t, tsp, ang)
    info = {"path": os.path.basename(path), "axis": axis, "duration_s": float(t[-1] - t[0]), "dt_gyro": dt,
            "nguon": "offboard chirp goc", "dt_goc_dat_ms": dt_sp * 1e3, "std_goc_dat_deg": float(np.degrees(exc)),
            "doan_offboard_s": [float(t0), float(t1)]}
    return dt, u, w, info, z


def write_proposal(path, ax, rep, base, g_new, k_rate):
    names = [f"MC_{AXES[ax]}RATE_{k}" for k in "PID"]
    lines = [f"# DE XUAT gains truc {AXES[ax]} (CHUA BAY KIEM CHUNG). Tao boi pi_tune.py", ""]
    if rep.get("canh_bao_chat_luong_du_lieu"):
        canh_bao = [k for k, v in rep["gates"].items() if not v["ok"]]
        lines += [f"# CANH BAO: cac cong sau KHONG dat (xem {os.path.basename(path)[:-4]}.json muc 'gates'): {', '.join(canh_bao)}",
                  "# De xuat nay chi tham khao; hay xem xet ky truoc khi quyet dinh dung.", ""]
    if abs(k_rate - 1.0) > 1e-6:
        lines += [f"# MC_{AXES[ax]}RATE_K = {k_rate:g} giu nguyen; gia tri duoi day la tham so P/I/D (PX4 tu nhan them K).", ""]
    lines += ["# De xuat:"] + [f"{n} {v:.5f}" for n, v in zip(names, g_new)]
    lines += ["", "# Hien tai (HOAN NGUYEN ve day neu co bat thuong):"] + [f"{n} {v:.5f}" for n, v in zip(names, base)]
    lines += ["", "# Truoc khi ap: ap tung truc mot, bay thu o do cao an toan, phi cong san sang lay lai quyen;",
              "# neu rung/mat on dinh -> ha canh va hoan nguyen ngay."]
    with open(path, "w") as f:
        f.write("\n".join(lines) + "\n")


def to_param_gains(rep, k_rate, base_raw):
    """Moi gains trong bao cao dang la gia tri HIEU DUNG (K x tham so): doi ve tham so P/I/D, giu ban hieu dung de tham khao."""
    rep["k_rate"] = k_rate
    rep["baseline_hieu_dung"] = rep["baseline"]
    rep["baseline"] = [float(v) for v in base_raw]
    for row in rep.get("ket_qua", {}).values():
        row["gains_hieu_dung"] = row["gains"]
        row["gains"] = [float(v) / k_rate for v in row["gains"]]


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ulog", required=True)
    ap.add_argument("--axis", type=int, nargs="+", default=[0], choices=[0, 1, 2], help="0 roll, 1 pitch, 2 yaw (--offboard: chi 0, 1)")
    ap.add_argument("--offboard", action="store_true", help="log kich thich chirp qua Offboard (nhan dang mien tan so, cong cu = goc dat)")
    ap.add_argument("--baseline", type=float, nargs=3, metavar=("P", "I", "D"), help="ghi de tham so P I D doc tu log (chi dung khi 1 truc)")
    ap.add_argument("--es-budget", type=int, default=P.ES_BUDGET)
    ap.add_argument("--ms-max", type=float, default=P.MS_MAX, help=f"nguong Ms manh cua cong cuoi (mac dinh {P.MS_MAX:g}; tran {MS_HARD_CAP:g})")
    ap.add_argument("--strict", action="store_true", help="bat buoc HET cac cong")
    ap.add_argument("--out", default="out")
    a = ap.parse_args()
    if a.ms_max > MS_HARD_CAP:
        sys.exit(f"--ms-max {a.ms_max} vuot tran {MS_HARD_CAP}")
    if a.offboard and any(x not in (0, 1) for x in a.axis):
        sys.exit("--offboard chi ho tro truc 0 (roll) va 1 (pitch)")
    if a.baseline and len(a.axis) > 1:
        sys.exit("--baseline chi dung voi 1 truc.")
    os.makedirs(a.out, exist_ok=True)
    has_tq, log_gains, log_par = log_info(a.ulog)
    print("Tham so PX4 trong log: " + ", ".join(f"{k}={v}" for k, v in log_par.items()))
    if not has_tq:
        sys.exit("Log khong co vehicle_torque_setpoint: dat SDLOG_PROFILE co 'System identification' va 'High rate' (vd 25) roi bay lai.")
    tagbase = os.path.splitext(os.path.basename(a.ulog))[0]
    rows = []
    for ax in a.axis:
        t0 = time.time()
        name = AXES[ax]
        row = {"axis": name}
        try:
            base = a.baseline or log_gains[name]
            if any(v is None for v in base):
                raise ValueError(f"Log khong co tham so gains {name}; dung --baseline P I D")
            k_rate = log_par.get(f"MC_{name}RATE_K")
            k_rate = 1.0 if k_rate is None else float(k_rate)
            if not k_rate > 0:
                raise ValueError(f"MC_{name}RATE_K={k_rate} khong hop le")
            cfg_kw = {k: float(log_par[p]) for k, p in (("gyro_cutoff", "IMU_GYRO_CUTOFF"), ("dgyro_cutoff", "IMU_DGYRO_CUTOFF"),
                                                       ("int_limit", INT_LIM[name])) if log_par.get(p) is not None}
            extra, hard = {}, P.HARD_GATES
            if a.offboard:
                import freq_id as F
                dt, u, w, info, z = load_offboard(a.ulog, ax)
                fr = F.analyse(dt, u, w, z, name)
                row["tan_so"] = {"coh_dai": fr["coh_dai_kich_thich"], "dai_Hz": fr["dai_kich_thich_Hz"], "wrms": fr["wrms"],
                                 "f_dung_duoc_Hz": fr["f_dung_duoc_Hz"], "p[b,c,tau_m,tau_d]": fr["p_fit[b,c,tau_m,tau_d]"]}
                fgates = {k: (v["ok"], v["info"]) for k, v in fr["gates"].items()}
                hard = P.HARD_GATES + tuple(fgates) + MODEL_HARD
                if "arx" not in fr:                              # khong khop duoc mo hinh: bao cao cong, khong toi uu
                    rep = {"label": f"{info['path']} axis{ax}", "baseline": [float(v) for v in base], "verdict": "khong_de_xuat",
                           "gates": {k: {"ok": bool(v[0]), "info": v[1], "bat_buoc": True} for k, v in fgates.items()},
                           "che_do_cong": "offboard", "canh_bao_chat_luong_du_lieu": True}
                    print(f"[{name}] KHONG khop duoc mo hinh tan so: " + ", ".join(k for k, v in fgates.items() if not v[0]))
                else:
                    extra = {"prefit": (fr["arx"], fr["delay"]), "extra_gates": fgates}
                    rep = None
            else:
                dt, u, w, info, z = P.load_ulog(a.ulog, ax)
                rep = None
            if abs(k_rate - 1.0) > 1e-6:
                print(f"[{name}] MC_{name}RATE_K={k_rate:g}: mo phong dung gains hieu dung = K x P/I/D")
            if rep is None:
                base_eff = [k_rate * float(v) for v in base]
                rep = P.run(dt, u, w, base_eff, f"{info['path']} axis{ax}", 35, False, info, z,
                            optimizer="es", es_budget=a.es_budget, cfg_kw=cfg_kw or None, strict=a.strict, hard_gates=hard,
                            ms_check=a.ms_max, ms_target=a.ms_max - 0.2, **extra)
                to_param_gains(rep, k_rate, base)
            if a.offboard:
                rep["che_do_cong"] = "strict" if a.strict else "offboard"
                rep["tan_so"] = row["tan_so"]
                rep["nhan_dang"] = info
            rep["tham_so_px4"] = {k: log_par.get(k) for k in FILTER_PARAMS + (f"MC_{name}RATE_K",)}
            tag = f"{tagbase}_axis{ax}"
            with open(os.path.join(a.out, f"proposal_{tag}.json"), "w") as f:
                json.dump(rep, f, indent=1, default=float)
            row.update(verdict=rep["verdict"], base=base,
                       gates_fail=[k + ("*" if v.get("bat_buoc") else "") for k, v in rep["gates"].items() if not v["ok"]],
                       canh_bao_chat_luong_du_lieu=rep.get("canh_bao_chat_luong_du_lieu", False))
            if rep["verdict"] == "de_xuat":
                g_new = rep["ket_qua"]["BO"]["gains"]
                row["gains_de_xuat"] = g_new
                write_proposal(os.path.join(a.out, f"proposal_{tag}.txt"), ax, rep, base, g_new, k_rate)
        except Exception as e:                                   # mot truc loi khong lam hong cac truc khac
            row.update(verdict="loi", loi=repr(e))
            print(f"[{name}] LOI: {e!r}")
        row["giay"] = round(time.time() - t0, 1)
        rows.append(row)
    lines = [f"Log: {a.ulog}   (loai: {'offboard chirp' if a.offboard else 'bay tay'}, cong: {'strict' if a.strict else 'mac dinh'})", ""]
    for r in rows:
        verdict = r["verdict"]
        if verdict == "de_xuat" and r.get("canh_bao_chat_luong_du_lieu"):
            verdict = "de_xuat (CO CANH BAO)"
        lines.append(f"{r['axis']:6s} {verdict:22s} {r['giay']:6.1f}s" +
                     (f"  gains de xuat {[round(x, 5) for x in r['gains_de_xuat']]} (hien tai {[round(x, 5) for x in r['base']]})" if "gains_de_xuat" in r else "") +
                     (f"  cong khong dat (* = bat buoc): {', '.join(r['gates_fail'])}" if r.get("gates_fail") else "") +
                     (f"  loi: {r['loi']}" if "loi" in r else ""))
    lines += ["", "Khong co dong 'de_xuat' = KHONG co khuyen nghi doi gains.",
              "Moi de xuat deu CHUA bay kiem chung -- nguoi dung quyet dinh cuoi cung co ap dung khong."]
    with open(os.path.join(a.out, "summary.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines))


if __name__ == "__main__":
    main()
