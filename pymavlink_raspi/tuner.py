"""
Chay tune/pi_tune.py nhu mot tien trinh con va doc ket qua proposal_*.json no ghi ra.
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
AXES = ("ROLL", "PITCH", "YAW")
BOUND_LO, BOUND_HI = 0.25, 4.0      # vung tim kiem cua bo toi uu: [0.25, 4] x gains dang bay (px4_hybrid_bo_tune.run)
EDGE_TOL = 0.03                     # trong 3% cua mep = coi nhu cham mep
MODEL_GATES = ("cong_cu_manh>=0.05", "rollout_skill>=0.3", "dau_he_so_b>0", "b_khong_trieu_tieu", "khop_baseline_da_bay")
# cac cong tren khong dat = mo hinh kem tin cay -> de xuat de sai nhat


def find_tune_script(explicit=None):
    """pi_tune.py phai nam canh px4_hybrid_bo_tune.py (thu muc tune/ cua du an)."""
    cands = [explicit] if explicit else [os.path.join(HERE, "..", "tune", "pi_tune.py")]
    for c in cands:
        c = os.path.abspath(c)
        d = os.path.dirname(c)
        if os.path.isfile(c) and (explicit or os.path.isfile(os.path.join(d, "px4_hybrid_bo_tune.py"))):
            return c
    return None


def run_tune(script, ulog, axes, out_dir, on_line=None, holder=None):
    """Chay pi_tune.py; moi dong in ra duoc dua cho on_line. holder['proc'] de ben ngoai co the huy. Tra ve ma thoat."""
    os.makedirs(out_dir, exist_ok=True)
    cmd = [sys.executable, "-u", script, "--ulog", ulog, "--axis", *map(str, axes), "--out", out_dir]
    env = dict(os.environ, PYTHONIOENCODING="utf-8")
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                            encoding="utf-8", errors="replace", env=env, cwd=os.path.dirname(script))
    if holder is not None:
        holder["proc"] = proc
    for line in proc.stdout:
        line = line.rstrip()
        if line and on_line:
            on_line(line)
    return proc.wait()


def edge_info(gains, base):
    """(ti le moi/cu tung he so, danh sach he so cham mep vung tim kiem nhu 'I /4', 'D x4')."""
    ratio, edge = [], []
    for k, g, b in zip("PID", gains, base):
        r = g / b if b else None
        ratio.append(r)
        if r is None:
            continue
        if r <= BOUND_LO * (1 + EDGE_TOL):
            edge.append(f"{k} /4")
        elif r >= BOUND_HI * (1 - EDGE_TOL):
            edge.append(f"{k} x4")
    return ratio, edge


def read_results(out_dir, ulog, axes):
    """{ten truc: {...}} tu cac file proposal_<log>_axis<N>.json. Moi gains la gia tri tham so P/I/D cua PX4 (pi_tune.py da tinh K).

    'gates_fail': cong chat luong du lieu khong dat (chi canh bao, khong chan de xuat).
    'canh_bao_toi_uu': canh bao cua ket qua toi uu (cai thien it, Ms vuot nguong).
    'canh_bao': True neu co bat ky canh bao nao o tren.
    'mo_hinh_yeu': cac cong cho thay mo hinh kem tin cay.
    'cham_mep': he so ket qua toi uu nam sat mep vung tim kiem [/4, x4] -- dau hieu toi uu chay theo mo hinh sai.
    'tham_so_px4': IMU_*_CUTOFF va MC_*RATE_K trong log."""
    tag = os.path.splitext(os.path.basename(ulog))[0]
    res = {}
    for ax in axes:
        row = {"axis": ax, "verdict": "loi", "baseline": None, "gains": None, "gates_fail": [], "ms": None, "canh_bao": False,
               "mo_hinh_yeu": [], "cham_mep": [], "ti_le": None, "gains_toi_uu": None, "tham_so_px4": None, "k_rate": None,
               "canh_bao_toi_uu": [], "loi": None}
        p = os.path.join(out_dir, f"proposal_{tag}_axis{ax}.json")
        if os.path.isfile(p):
            with open(p) as f:
                rep = json.load(f)
            row["verdict"] = rep.get("verdict", "loi")
            row["baseline"] = rep.get("baseline")
            row["canh_bao_toi_uu"] = list(rep.get("canh_bao_toi_uu", []))
            row["loi"] = rep.get("loi")
            gates = rep.get("gates", {})
            row["gates_fail"] = [{"ten": k, "info": v["info"], "bat_buoc": bool(v.get("bat_buoc"))} for k, v in gates.items() if not v["ok"]]
            row["mo_hinh_yeu"] = [f"{k}: {gates[k]['info']}" for k in MODEL_GATES if k in gates and not gates[k]["ok"]]
            row["tham_so_px4"] = rep.get("tham_so_px4")
            row["k_rate"] = rep.get("k_rate")
            kq = rep.get("ket_qua", {})
            if "BO" in kq:                                       # ca khi khong de xuat: van cho xem ket qua toi uu
                g, b = kq["BO"]["gains"], row["baseline"] or kq["baseline"]["gains"]
                row["gains_toi_uu"] = g
                row["ti_le"], row["cham_mep"] = edge_info(g, b)
            if row["verdict"] == "de_xuat":
                row["gains"] = kq["BO"]["gains"]
                row["ms"] = kq["BO"].get("Ms_manh")
                row["cost"] = [kq["baseline"].get("cost_xau_nhat"), kq["BO"].get("cost_xau_nhat")]
            row["canh_bao"] = bool(row["gates_fail"] or row["canh_bao_toi_uu"])
        res[AXES[ax]] = row
    summary = os.path.join(out_dir, "summary.txt")
    text = ""
    if os.path.isfile(summary):
        with open(summary, encoding="utf-8", errors="replace") as f:
            text = f.read()
    return res, text
