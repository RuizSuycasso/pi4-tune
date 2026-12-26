"""
Nhan dang vong rate tu ULog bay tay + de xuat gains PID (ES). Chay tren Raspberry Pi 4 (tram goi tu dong) hoac tay.
CHI DE XUAT: khong ket noi PX4, khong ap gains. Ket qua ghi trong thu muc --out:
  proposal_<log>_axis<N>.json   bao cao day du (cong, mo hinh, Ms, chi phi, canh bao)
  proposal_<log>_axis<N>.txt    gains de xuat + gains hien tai (de hoan nguyen)
  summary.txt                   bang tong hop moi truc

Log: phi cong tu danh can kich thich roll/pitch (Stabilized/Altitude); log phai co vehicle_torque_setpoint (SDLOG_PROFILE 25).
Bien cong cu = can dieu khien cua phi cong (manual_control_setpoint).
Mac dinh moi cong chat luong chi la CANH BAO va LUON co gains de xuat cho moi truc tinh duoc; --strict: bat buoc het cong.

He so MC_*RATE_K: PX4 nhan K vao P, I, D. Mo phong dung gains HIEU DUNG (K x P/I/D); gains de xuat ghi ra la gia tri tham so
P/I/D (da chia lai cho K) de ghi thang vao PX4 voi K giu nguyen.

Vi du:
  python3 pi_tune.py --ulog flight.ulg --axis 0 1                # roll, pitch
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
MS_HARD_CAP = 2.5


def log_info(path):
    """(co torque setpoint?, gains [truc] -> (P, I, D), tham so PX4 lien quan) tu tham so dau log."""
    from pyulog import ULog
    ul = ULog(path, message_name_filter_list=["vehicle_torque_setpoint"])
    has_tq = any(d.name == "vehicle_torque_setpoint" for d in ul.data_list)
    par = ul.initial_parameters
    gains = {a: [par.get(f"MC_{a}RATE_{k}") for k in "PID"] for a in AXES}
    names = FILTER_PARAMS + tuple(f"MC_{a}RATE_K" for a in AXES) + tuple(INT_LIM.values())
    return has_tq, gains, {n: par.get(n) for n in names}


def write_proposal(path, ax, rep, base, g_new, k_rate):
    names = [f"MC_{AXES[ax]}RATE_{k}" for k in "PID"]
    lines = [f"# DE XUAT gains truc {AXES[ax]} (CHUA BAY KIEM CHUNG). Tao boi pi_tune.py", ""]
    canh_bao = [k for k, v in rep["gates"].items() if not v["ok"]]
    if canh_bao:
        lines += [f"# CANH BAO: cac cong sau KHONG dat (xem {os.path.basename(path)[:-4]}.json muc 'gates'): {', '.join(canh_bao)}"]
    for c in rep.get("canh_bao_toi_uu", []):
        lines += [f"# CANH BAO toi uu: {c}"]
    if canh_bao or rep.get("canh_bao_toi_uu"):
        lines += ["# Xem xet ky truoc khi quyet dinh dung de xuat nay.", ""]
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
    ap.add_argument("--axis", type=int, nargs="+", default=[0], choices=[0, 1, 2], help="0 roll, 1 pitch, 2 yaw")
    ap.add_argument("--baseline", type=float, nargs=3, metavar=("P", "I", "D"), help="ghi de tham so P I D doc tu log (chi dung khi 1 truc)")
    ap.add_argument("--es-budget", type=int, default=P.ES_BUDGET)
    ap.add_argument("--ms-max", type=float, default=P.MS_MAX, help=f"nguong Ms manh cua cong cuoi (mac dinh {P.MS_MAX:g}; tran {MS_HARD_CAP:g})")
    ap.add_argument("--strict", action="store_true", help="bat buoc HET cac cong va dieu kien toi uu (mac dinh: chi canh bao, luon de xuat)")
    ap.add_argument("--out", default="out")
    a = ap.parse_args()
    if a.ms_max > MS_HARD_CAP:
        sys.exit(f"--ms-max {a.ms_max} vuot tran {MS_HARD_CAP}")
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
            dt, u, w, info, z = P.load_ulog(a.ulog, ax)
            if z is None:
                print(f"[{name}] CANH BAO: log khong co manual_control_setpoint -> khong co bien cong cu, nhan dang OLS de lech")
            if abs(k_rate - 1.0) > 1e-6:
                print(f"[{name}] MC_{name}RATE_K={k_rate:g}: mo phong dung gains hieu dung = K x P/I/D")
            base_eff = [k_rate * float(v) for v in base]
            rep = P.run(dt, u, w, base_eff, f"{info['path']} axis{ax}", 35, False, info, z,
                        optimizer="es", es_budget=a.es_budget, cfg_kw=cfg_kw or None, strict=a.strict,
                        ms_check=a.ms_max, ms_target=a.ms_max - 0.2)
            to_param_gains(rep, k_rate, base)
            rep["tham_so_px4"] = {k: log_par.get(k) for k in FILTER_PARAMS + (f"MC_{name}RATE_K",)}
            tag = f"{tagbase}_axis{ax}"
            with open(os.path.join(a.out, f"proposal_{tag}.json"), "w") as f:
                json.dump(rep, f, indent=1, default=float)
            row.update(verdict=rep["verdict"], base=base,
                       gates_fail=[k + ("*" if v.get("bat_buoc") else "") for k, v in rep["gates"].items() if not v["ok"]],
                       canh_bao_toi_uu=rep.get("canh_bao_toi_uu", []))
            if rep["verdict"] == "de_xuat":
                g_new = rep["ket_qua"]["BO"]["gains"]
                row["gains_de_xuat"] = g_new
                write_proposal(os.path.join(a.out, f"proposal_{tag}.txt"), ax, rep, base, g_new, k_rate)
        except Exception as e:                                   # mot truc loi khong lam hong cac truc khac
            row.update(verdict="loi", loi=repr(e))
            print(f"[{name}] LOI: {e!r}")
        row["giay"] = round(time.time() - t0, 1)
        rows.append(row)
    lines = [f"Log: {a.ulog}   (cong: {'strict' if a.strict else 'chi canh bao'})", ""]
    for r in rows:
        verdict = r["verdict"]
        if verdict == "de_xuat" and (r.get("gates_fail") or r.get("canh_bao_toi_uu")):
            verdict = "de_xuat (CO CANH BAO)"
        lines.append(f"{r['axis']:6s} {verdict:22s} {r['giay']:6.1f}s" +
                     (f"  gains de xuat {[round(x, 5) for x in r['gains_de_xuat']]} (hien tai {[round(x, 5) for x in r['base']]})" if "gains_de_xuat" in r else "") +
                     (f"  cong khong dat: {', '.join(r['gates_fail'])}" if r.get("gates_fail") else "") +
                     (f"  toi uu: {'; '.join(r['canh_bao_toi_uu'])}" if r.get("canh_bao_toi_uu") else "") +
                     (f"  loi: {r['loi']}" if "loi" in r else ""))
    lines += ["", "'de_xuat (CO CANH BAO)' = co gains de xuat nhung du lieu / toi uu co diem khong dat: xem ky truoc khi dung.",
              "Moi de xuat deu CHUA bay kiem chung -- nguoi dung quyet dinh cuoi cung co ap dung khong."]
    with open(os.path.join(a.out, "summary.txt"), "w") as f:
        f.write("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines))


if __name__ == "__main__":
    main()
