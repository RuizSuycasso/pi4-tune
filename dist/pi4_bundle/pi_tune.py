"""
Chay tren Raspberry Pi 4: nhan dang vong rate tu ULog + de xuat gains PID (ES), co cong an toan.
CHI DE XUAT: khong ket noi PX4, khong ap gains. Ket qua ghi trong thu muc --out:
  proposal_<log>_axis<N>.json   bao cao day du (cong, mo hinh, Ms, chi phi)
  proposal_<log>_axis<N>.txt    gains de xuat + gains hien tai (de hoan nguyen), khi co de xuat
  summary.txt                   bang tong hop moi truc

Mac dinh (che do "canh_bao"): CHI can log dai >= 30s la du de tinh va in de xuat (neu toi uu cai thien
duoc). Cac cong khac (tan so log, kich thich, chat luong mo hinh, Ms...) CHI in ra nhu CANH BAO kem
theo ket qua -- khong con chan viec tinh/de xuat. Phi cong la nguoi xem bao cao va tu quyet dinh co
dung de xuat do khong. Dung --strict de quay lai kieu cu: phai dat HET cac cong moi in 'de_xuat'.

Vi du:
  python3 pi_tune.py --ulog flight.ulg --axis 0 1            # log co vehicle_torque_setpoint
  python3 pi_tune.py --ulog flight.ulg --axis 0 --acro       # log ACRO khong co torque setpoint (u dung lai, gan dung)
  python3 pi_tune.py --ulog flight.ulg --axis 0 --strict     # che do cu: phai qua het cong moi de xuat
"""
import argparse
import json
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
for p in (HERE, os.path.join(HERE, "..", "src")):
    sys.path.insert(0, p)
import px4_hybrid_bo_tune as P  # noqa: E402

AXES = ("ROLL", "PITCH", "YAW")


FILTER_PARAMS = ("IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF")


def log_info(path):
    """(co torque setpoint?, gains hien tai [axis] -> (P, I, D), tham so loc + MC_*RATE_K) tu ULog."""
    from pyulog import ULog
    ul = ULog(path, message_name_filter_list=["vehicle_torque_setpoint"])
    has_tq = any(d.name == "vehicle_torque_setpoint" for d in ul.data_list)
    par = ul.initial_parameters
    gains = {a: [par.get(f"MC_{a}RATE_{k}") for k in "PID"] for a in AXES}
    extra = {n: par.get(n) for n in FILTER_PARAMS + tuple(f"MC_{a}RATE_K" for a in AXES)}
    return has_tq, gains, extra


def write_proposal(path, ax, rep, base, g_new):
    names = [f"MC_{AXES[ax]}RATE_{k}" for k in "PID"]
    lines = [f"# DE XUAT gains truc {AXES[ax]} (CHUA BAY, CHUA qua SITL). Tao boi pi_tune.py", ""]
    if rep.get("canh_bao_chat_luong_du_lieu"):
        canh_bao = [k for k, v in rep["gates"].items() if not v["ok"]]
        lines += [f"# CANH BAO: cac cong sau KHONG dat (xem {os.path.basename(path)[:-4]}.json muc 'gates'): {', '.join(canh_bao)}",
                  "# De xuat nay chi tham khao; hay xem xet ky truoc khi quyet dinh dung.", ""]
    lines += ["# De xuat:"] + [f"{n} {v:.5f}" for n, v in zip(names, g_new)]
    lines += ["", "# Hien tai (HOAN NGUYEN ve day neu co bat thuong):"] + [f"{n} {v:.5f}" for n, v in zip(names, base)]
    lines += ["", "# Bat buoc truoc khi ap: (1) SITL, (2) bay thu o do cao du, co cong tac lay lai quyen,",
              "# (3) ap tung truc mot, tang dan, (4) neu rung/ON dinh xau -> hoan nguyen ngay."]
    open(path, "w").write("\n".join(lines) + "\n")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--ulog", required=True)
    ap.add_argument("--axis", type=int, nargs="+", default=[0], choices=[0, 1, 2], help="0 roll, 1 pitch, 2 yaw")
    ap.add_argument("--acro", action="store_true", help="bat buoc neu log khong co vehicle_torque_setpoint")
    ap.add_argument("--baseline", type=float, nargs=3, metavar=("P", "I", "D"), help="ghi de gains hien tai doc tu log (chi dung khi 1 truc)")
    ap.add_argument("--es-budget", type=int, default=P.ES_BUDGET)
    ap.add_argument("--strict", action="store_true", help="che do cu: phai dat HET cong moi de xuat (mac dinh chi can du_dai>=30s, cong khac chi canh bao)")
    ap.add_argument("--out", default="out")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    has_tq, log_gains, log_par = log_info(a.ulog)
    print("Tham so PX4 trong log: " + ", ".join(f"{k}={v}" for k, v in log_par.items()))
    if not has_tq and not a.acro:
        sys.exit("Log khong co vehicle_torque_setpoint. Neu log o che do ACRO, chay lai voi --acro "
                 "(u se duoc dung lai tu PID, chi gan dung). Neu khong, can log moi (SDLOG_PROFILE).")
    if has_tq and a.acro:
        print("Log co torque setpoint that; bo qua --acro.")
        a.acro = False
    if a.baseline and len(a.axis) > 1:
        sys.exit("--baseline chi dung voi 1 truc.")
    tagbase = os.path.splitext(os.path.basename(a.ulog))[0]
    rows = []
    for ax in a.axis:
        t0 = time.time()
        row = {"axis": AXES[ax]}
        try:
            cfg_kw = None
            if a.acro:
                dt, u, w, info, z, g_log, cfg_kw = P.load_ulog_acro(a.ulog, ax)
                base = a.baseline or g_log.tolist()
            else:
                dt, u, w, info, z = P.load_ulog(a.ulog, ax)
                base = a.baseline or log_gains[AXES[ax]]
                if any(v is None for v in base):
                    sys.exit(f"Log khong co tham so gains {AXES[ax]}; dung --baseline P I D.")
                cfg_kw = {k: float(log_par[p]) for k, p in (("gyro_cutoff", "IMU_GYRO_CUTOFF"), ("dgyro_cutoff", "IMU_DGYRO_CUTOFF"))
                          if log_par.get(p) is not None} or None          # mo phong dung bo loc that cua may bay
            k_rate = log_par.get(f"MC_{AXES[ax]}RATE_K")
            if k_rate is not None and abs(k_rate - 1.0) > 1e-6:
                print(f"CANH BAO: MC_{AXES[ax]}RATE_K={k_rate} != 1 -- PX4 nhan them he so nay vao P/I/D, mo phong KHONG tinh he so K")
            rep = P.run(dt, u, w, base, f"{info['path']} axis{ax}", 35, False, info, z,
                        optimizer="es", es_budget=a.es_budget, cfg_kw=cfg_kw, strict=a.strict)
            rep["u_dung_lai"] = bool(a.acro)
            rep["tham_so_px4"] = {k: log_par.get(k) for k in FILTER_PARAMS + (f"MC_{AXES[ax]}RATE_K",)}
            tag = f"{tagbase}_axis{ax}"
            json.dump(rep, open(os.path.join(a.out, f"proposal_{tag}.json"), "w"), indent=1, default=float)
            row.update(verdict=rep["verdict"], dt_ms=dt * 1e3, base=base,
                       gates_fail=[k for k, v in rep["gates"].items() if not v["ok"]],
                       canh_bao_chat_luong_du_lieu=rep.get("canh_bao_chat_luong_du_lieu", False))
            if rep["verdict"] == "de_xuat":
                g_new = rep["ket_qua"]["BO"]["gains"]
                row["gains_de_xuat"] = g_new
                write_proposal(os.path.join(a.out, f"proposal_{tag}.txt"), ax, rep, base, g_new)
        except SystemExit:
            raise
        except Exception as e:                                   # mot truc loi khong lam hong cac truc khac
            row.update(verdict="loi", loi=repr(e))
        row["giay"] = round(time.time() - t0, 1)
        rows.append(row)
    lines = [f"Log: {a.ulog}   (u dung lai: {a.acro}, che do: {'strict' if a.strict else 'canh_bao'})", ""]
    for r in rows:
        verdict = r["verdict"]
        if verdict == "de_xuat" and r.get("canh_bao_chat_luong_du_lieu"):
            verdict = "de_xuat (CO CANH BAO)"
        lines.append(f"{r['axis']:6s} {verdict:22s} {r['giay']:6.1f}s" +
                     (f"  gains de xuat {[round(x, 4) for x in r['gains_de_xuat']]} (hien tai {[round(x, 4) for x in r['base']]})" if "gains_de_xuat" in r else "") +
                     (f"  cong khong dat (xem co bat buoc hay chi canh bao trong proposal_*.json): {', '.join(r['gates_fail'])}" if r.get("gates_fail") else "") +
                     (f"  loi: {r['loi']}" if "loi" in r else ""))
    lines += ["", "Khong co dong 'de_xuat' = KHONG co khuyen nghi doi gains.",
              "'de_xuat (CO CANH BAO)' = co de xuat nhung mot so cong chat luong du lieu khong dat; xem ky truoc khi quyet dinh dung.",
              "Moi de xuat (co canh bao hay khong) deu CHUA bay, CHUA qua SITL -- nguoi lai la nguoi quyet dinh cuoi cung co ap dung khong."]
    open(os.path.join(a.out, "summary.txt"), "w").write("\n".join(lines) + "\n")
    print("\n" + "\n".join(lines))


if __name__ == "__main__":
    main()
