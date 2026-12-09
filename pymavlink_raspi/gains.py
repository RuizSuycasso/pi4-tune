"""
Doc / ghi gains PID vong rate (MC_ROLLRATE_*, MC_PITCHRATE_*, MC_YAWRATE_*) cua PX4.

Moi lan ghi: chi khi da disarm, kiem tra gioi han, luu gains cu ra file truoc, ghi tung tham so va doc lai xac nhan.
"""
import glob
import json
import math
import os
import time

AXES = ("ROLL", "PITCH", "YAW")
MAX_RATIO = 4.0            # gains moi phai nam trong [1/4, 4] lan gains dang bay (trung voi bien tim kiem cua bo toi uu)
BASE_TOL = 0.02            # gains tren PX4 phai khop gains trong log (2%) thi de xuat moi con hieu luc


class GainError(RuntimeError):
    pass


def names(ax):
    return [f"MC_{AXES[ax]}RATE_{k}" for k in "PID"]


def read_axis(link, ax):
    return [link.param_get(n) for n in names(ax)]


def read_all(link):
    return {AXES[ax]: read_axis(link, ax) for ax in range(3)}


EXTRA_PARAMS = (("IMU_GYRO_CUTOFF", "IMU_DGYRO_CUTOFF", "MC_ROLLRATE_K", "MC_PITCHRATE_K")       # vong rate: bo toi uu khong chinh
                + ("MAV_FWDEXTSP", "COM_OF_LOSS_T", "COM_OBL_RC_ACT", "SDLOG_PROFILE", "BAT1_N_CELLS"))   # cau hinh cho kich thich Offboard


def read_extra(link):
    """Tham so khong ghi nhung can xem: bo loc gyro, he so K, cau hinh Offboard / ghi log / pin. Thieu tham so -> None."""
    out = {}
    for n in EXTRA_PARAMS:
        try:
            out[n] = link.param_get(n)
        except Exception:
            out[n] = None
    return out


def validate(new, current, expected_base):
    if len(new) != 3 or not all(math.isfinite(v) and v >= 0 for v in new):
        raise GainError(f"Gains de xuat khong hop le: {new}")
    for c, b in zip(current, expected_base):
        if abs(c - b) > BASE_TOL * max(abs(b), 1e-6):
            raise GainError(f"Gains tren PX4 {current} khac gains luc bay log {list(expected_base)}: "
                            "de xuat khong con ung voi cau hinh hien tai, can bay log moi")
    for v, c in zip(new, current):
        if c > 0 and not (c / MAX_RATIO - 1e-9 <= v <= c * MAX_RATIO + 1e-9):
            raise GainError(f"Gains de xuat {new} vuot gioi han x{MAX_RATIO:g} so voi hien tai {current}")
        if c == 0 and v != 0:
            raise GainError("Tham so dang bang 0 tren PX4, khong tu dong bat len")


def apply_axis(link, ax, new, expected_base, backup_dir, source=""):
    """Ghi gains 1 truc. Tra ve duong dan file sao luu."""
    link.require_ready()
    new = [float(v) for v in new]
    current = read_axis(link, ax)
    validate(new, current, expected_base)
    os.makedirs(backup_dir, exist_ok=True)
    path = os.path.join(backup_dir, f"gains_{time.strftime('%Y%m%d_%H%M%S')}_{AXES[ax]}.json")
    rec = {"time": time.strftime("%Y-%m-%d %H:%M:%S"), "axis": AXES[ax], "source": source,
           "truoc": dict(zip(names(ax), current)), "sau": dict(zip(names(ax), new)), "hoan_nguyen": False}
    with open(path, "w") as f:
        json.dump(rec, f, indent=1)
    done = []
    try:
        for n, v in zip(names(ax), new):
            link.require_ready()
            link.param_set_float(n, v)
            done.append(n)
    except Exception as e:
        failed = []                                             # ghi do dang: tra cac tham so da ghi ve gia tri cu
        for n in done:
            try:
                link.param_set_float(n, rec["truoc"][n])
            except Exception:
                failed.append(n)
        os.remove(path)
        tail = f" KHONG tra lai duoc {failed}: hay kiem tra bang QGroundControl!" if failed else " Da tra lai gains cu."
        raise GainError(f"Ghi gains {AXES[ax]} that bai ({e}).{tail}")
    return path


def rollback(link, path):
    """Tra gains ve gia tri 'truoc' trong file sao luu."""
    link.require_ready()
    with open(path) as f:
        rec = json.load(f)
    for n, v in rec["truoc"].items():
        link.param_set_float(n, v)
    rec["hoan_nguyen"] = True
    with open(path, "w") as f:
        json.dump(rec, f, indent=1)
    return rec


def list_backups(backup_dir, limit=10):
    out = []
    for p in sorted(glob.glob(os.path.join(backup_dir, "gains_*.json")), reverse=True)[:limit]:
        try:
            with open(p) as f:
                rec = json.load(f)
            rec["file"] = os.path.basename(p)
            out.append(rec)
        except Exception:
            pass
    return out
