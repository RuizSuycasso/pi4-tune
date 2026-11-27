"""
Chay pi_tune.py (khong sua) nhu mot tien trinh con va doc ket qua proposal_*.json no ghi ra.
"""
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
AXES = ("ROLL", "PITCH", "YAW")


def find_tune_script(explicit=None):
    """pi_tune.py phai nam canh px4_hybrid_bo_tune.py (nhu trong pi4_bundle)."""
    cands = [explicit] if explicit else [
        os.path.join(HERE, "..", "pi4_bundle", "pi_tune.py"),
        os.path.join(HERE, "..", "dist", "pi4_bundle", "pi_tune.py"),
        os.path.join(HERE, "..", "pi_tune.py"),
        os.path.join(os.path.expanduser("~"), "pi4_bundle", "pi_tune.py"),
    ]
    for c in cands:
        c = os.path.abspath(c)
        if os.path.isfile(c) and (explicit or os.path.isfile(os.path.join(os.path.dirname(c), "px4_hybrid_bo_tune.py"))):
            return c
    return None


def run_tune(script, ulog, axes, out_dir, acro=False, on_line=None, holder=None):
    """Chay pi_tune.py; moi dong in ra duoc dua cho on_line. holder['proc'] de ben ngoai co the huy. Tra ve ma thoat."""
    os.makedirs(out_dir, exist_ok=True)
    cmd = [sys.executable, "-u", script, "--ulog", ulog, "--axis", *map(str, axes), "--out", out_dir]
    if acro:
        cmd.append("--acro")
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


def read_results(out_dir, ulog, axes):
    """{ten truc: {'verdict', 'baseline', 'gains', 'gates_fail', 'ms', 'canh_bao'}} tu cac file proposal_<log>_axis<N>.json.

    'canh_bao' = True nghia la co de xuat (verdict == 'de_xuat') nhung mot so cong CHAT LUONG DU LIEU
    (khong phai cong bat buoc du_dai>=30s) khong dat; xem pi_tune.py muc che do 'canh_bao'. Phi cong
    nen doc gates_fail truoc khi quyet dinh ap dung."""
    tag = os.path.splitext(os.path.basename(ulog))[0]
    res = {}
    for ax in axes:
        row = {"axis": ax, "verdict": "loi", "baseline": None, "gains": None, "gates_fail": [], "ms": None, "canh_bao": False}
        p = os.path.join(out_dir, f"proposal_{tag}_axis{ax}.json")
        if os.path.isfile(p):
            with open(p) as f:
                rep = json.load(f)
            row["verdict"] = rep.get("verdict", "loi")
            row["baseline"] = rep.get("baseline")
            row["canh_bao"] = bool(rep.get("canh_bao_chat_luong_du_lieu", False))
            row["gates_fail"] = [f"{k}: {v['info']}" for k, v in rep.get("gates", {}).items() if not v["ok"]]
            kq = rep.get("ket_qua", {})
            if row["verdict"] == "de_xuat":
                row["gains"] = kq["BO"]["gains"]
                row["ms"] = kq["BO"].get("Ms_manh")
                row["cost"] = [kq["baseline"].get("cost_xau_nhat"), kq["BO"].get("cost_xau_nhat")]
        res[AXES[ax]] = row
    summary = os.path.join(out_dir, "summary.txt")
    text = open(summary, encoding="utf-8", errors="replace").read() if os.path.isfile(summary) else ""
    return res, text
