"""
Nhan dang vong rate trong mien tan so, co bien cong cu (IV tan so).

G_hat(f) = P_zw(f) / P_zu(f)        z = bien cong cu ngoai sinh (kich thich cong vao torque, hoac can phi cong)
                                    u = torque setpoint, w = gyro. Vi z khong tuong quan voi nhieu/phan hoi,
                                    ti so pho cheo cho G khong lech do vong kin (tuong tu IV theo thoi gian).
coherence_zu(f) = |P_zu|^2 / (P_zz P_uu) cho biet tan so nao cong cu du manh (chi dung cac bin co coh >= coh_min).

Mo hinh vat ly lien tuc:  G(s) = b / (s + c) * 1/(tau_m s + 1) * exp(-tau_d s)
  b: he so mo-men/quan tinh [rad/s^2 / don vi u], c: can tuyen tinh, tau_m: dong co+ESC, tau_d: tre.
Roi rac hoa ZOH (c2d) sang ARX bac 2 cho pipeline BO.

Chay:  .venv/bin/python src/freq_id.py --ulog data/raw_logs/log_17_*.ulg --axis 0
"""
import argparse
import glob
import json
import os
import sys

import numpy as np
from scipy import signal
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import px4_hybrid_bo_tune as P  # noqa: E402


def frf_iv(u, w, z, dt, seg_s=15.0, coh_min=0.2, fmin=0.15, fmax=40.0):
    """Tra ve (f, G, coh_zu, mask). mask = bin duoc phep dung."""
    nper = int(seg_s / dt)
    f, Pzu = signal.csd(z, u, fs=1 / dt, nperseg=nper, noverlap=nper // 2, detrend="linear")
    _, Pzw = signal.csd(z, w, fs=1 / dt, nperseg=nper, noverlap=nper // 2, detrend="linear")
    _, Pzz = signal.welch(z, fs=1 / dt, nperseg=nper, noverlap=nper // 2, detrend="linear")
    _, Puu = signal.welch(u, fs=1 / dt, nperseg=nper, noverlap=nper // 2, detrend="linear")
    G = Pzw / (Pzu + 1e-30)
    coh = np.abs(Pzu) ** 2 / (Pzz * Puu + 1e-30)
    mask = (coh >= coh_min) & (f >= fmin) & (f <= fmax)
    return f, G, coh, mask


def G_model(p, f):
    b, c, tm, td = p
    s = 2j * np.pi * f
    return b / (s + c) / (tm * s + 1) * np.exp(-s * td)


def fit_physical(f, G, coh, mask, p0s=((150, 1.0, 0.03, 0.005), (80, 0.5, 0.05, 0.01), (300, 2.0, 0.02, 0.002))):
    """Khop log-phuc G_model voi G_hat, trong so ~ coherence. Tra ve (p, rms_log_err, so_bin)."""
    fm, Gm, wt = f[mask], G[mask], np.sqrt(coh[mask] / (1 - coh[mask] + 1e-3))
    if len(fm) < 8:
        return None, np.inf, int(len(fm))

    def res(lp):
        p = np.exp(lp)
        r = np.log(G_model(p, fm) / Gm)
        r = (r.real + 1j * ((r.imag + np.pi) % (2 * np.pi) - np.pi))           # gap pha ve [-pi, pi]
        return np.concatenate([wt * r.real, wt * r.imag])

    best = None
    lo, hi = np.log([5, 0.01, 0.003, 0.0005]), np.log([2000, 20, 0.2, 0.05])
    for p0 in p0s:
        try:
            s = least_squares(res, np.log(p0), bounds=(lo, hi))
        except Exception:
            continue
        if best is None or s.cost < best.cost:
            best = s
    p = np.exp(best.x)
    rms = float(np.sqrt(np.mean(np.abs(np.log(G_model(p, fm) / Gm)) ** 2)))
    return p, rms, int(len(fm))


PRIOR_VAT_LY = {"b": (165.0, 0.40), "c": (0.8, 1.0), "tau_m": (0.035, 0.5)}   # (gia tri, sigma cua ln); Bang 2.1, uoc luong chua do


def fit_physical_map(f, G, coh, mask, dt_seg_eff, prior=None, temper=1.0, p0s=((150, 1.0, 0.03, 0.005), (80, 0.5, 0.05, 0.01), (300, 2.0, 0.02, 0.002))):
    """Khop MAP: phan du du lieu duoc chuan hoa thanh don vi chi-binh-phuong. Voi n_eff lan trung binh va do ket hop g2,
    phuong sai cua ln|G| va pha xap xi (1-g2)/(2 n_eff g2) -> trong so = sqrt(2 n_eff g2/(1-g2)). Tien nghiem vat ly them nhu quan sat gia:
    (ln theta - ln theta0)/sigma. Tra ve dict gom p, sigma_ln_b (chi tu du lieu va sau khi them tien nghiem), do lech tien nghiem.
    n_eff chi la uoc luong gan dung (Welch chong 50%), nen sigma tinh ra la cap do lon, khong phai khoang tin cay chinh xac."""
    fm, Gm = f[mask], G[mask]
    if len(fm) < 8:
        return None
    g2 = np.clip(coh[mask], 1e-3, 0.995)
    wt = np.sqrt(2 * dt_seg_eff * g2 / (1 - g2) / temper)       # temper > 1: lam phang kha nang (du lieu bi sai he thong, khong chi nhieu)
    names = ["b", "c", "tau_m", "tau_d"]

    def data_res(lp):
        r = np.log(G_model(np.exp(lp), fm) / Gm)
        r = r.real + 1j * ((r.imag + np.pi) % (2 * np.pi) - np.pi)
        return np.concatenate([wt * r.real, wt * r.imag])

    def prior_res(lp):
        return np.array([(lp[i] - np.log(prior[n][0])) / prior[n][1] for i, n in enumerate(names) if prior and n in prior])

    def full(lp):
        return np.concatenate([data_res(lp), prior_res(lp)])

    lo, hi = np.log([5, 0.01, 0.003, 0.0005]), np.log([2000, 20, 0.2, 0.05])
    best = None
    for p0 in p0s:
        try:
            s_ = least_squares(full, np.log(p0), bounds=(lo, hi))
        except Exception:
            continue
        if best is None or s_.cost < best.cost:
            best = s_
    lp = best.x

    def sig_lnb(res_fn):
        J = least_squares(res_fn, lp, bounds=(lo, hi), max_nfev=1).jac
        cov = np.linalg.pinv(J.T @ J, rcond=1e-10)
        return float(np.sqrt(max(cov[0, 0], 0)))

    return {"p": np.exp(lp), "sigma_lnb_post": sig_lnb(full),
            "sigma_lnb_du_lieu": sig_lnb(data_res), "n_bin": int(len(fm)),
            "chi2_du_lieu_tren_bin": float(np.sum(data_res(lp) ** 2) / (2 * len(fm)))}


def to_arx(p, dt):
    """Roi rac hoa ZOH G(s)=b/((s+c)(tm s+1)) -> ARX bac 2 (a1,a2,b1,b2) + tre thuan tuy d (mau)."""
    b, c, tm, td = p
    num = [b / tm]
    den = np.polymul([1, c], [1, 1 / tm])
    sys_d = signal.cont2discrete((num, den), dt, method="zoh")
    nd, dd = np.squeeze(sys_d[0]), np.squeeze(sys_d[1])
    a1, a2 = -dd[1], -dd[2]
    b1, b2 = nd[1], nd[2]
    d = int(round(td / dt))                        # tre thuan tuy (mau); ZOH cho (b1 z^-1 + b2 z^-2) khong co tre them
    return [float(a1), float(a2), float(b1), float(b2)], d


def split_half(u, w, z, dt, **kw):
    h = len(u) // 2
    out = []
    for sl in (slice(0, h), slice(h, None)):
        f, G, coh, m = frf_iv(u[sl], w[sl], z[sl], dt, **kw)
        p, rms, nb = fit_physical(f, G, coh, m)
        out.append((None if p is None else p.tolist(), rms, nb))
    return out


def freq_gates(row, coh_band_med):
    """Cong cho mo hinh tan so: (1) cong cu manh trong dai 1-20 Hz, (2) b tai lap giua hai nua log (<=25%),
    (3) b khong cham can, (4) du bin dung duoc."""
    g = {}
    g["coherence_cong_cu>=0.3"] = (bool(coh_band_med >= 0.3), f"coh_trung_vi(1-20Hz)={coh_band_med:.2f}")
    ba, bb = row["nua_dau"][0], row["nua_sau"][0]
    if ba and bb:
        rel = abs(ba[0] - bb[0]) / (0.5 * (ba[0] + bb[0]))
        g["b_tai_lap_2_nua<=25%"] = (bool(rel <= 0.25), f"b nua dau={ba[0]:.0f}, nua sau={bb[0]:.0f} (lech {rel*100:.0f}%)")
    else:
        g["b_tai_lap_2_nua<=25%"] = (False, "khong khop duoc mot nua")
    p = row["p_fit[b,c,tau_m,tau_d]"]
    g["b_khong_cham_can"] = (bool(p is not None and 5.5 < p[0] < 1900), f"b={None if p is None else round(p[0])}")
    g["du_bin>=60"] = (bool(row["n_bin_dung_duoc"] >= 60), f"{row['n_bin_dung_duoc']} bin")
    return g


def analyse(dt, u, w, z, label="", plot_to=None, **kw):
    f, G, coh, m = frf_iv(u, w, z, dt, **kw)
    p, rms, nb = fit_physical(f, G, coh, m)
    halves = split_half(u, w, z, dt, **kw)
    row = {"label": label, "n_bin_dung_duoc": nb, "coh_trung_vi": float(np.median(coh[(f > 0.15) & (f < 40)])),
           "f_dung_duoc_Hz": [float(f[m].min()), float(f[m].max())] if m.any() else None,
           "p_fit[b,c,tau_m,tau_d]": None if p is None else [float(x) for x in p], "rms_log_err": rms,
           "nua_dau": halves[0], "nua_sau": halves[1]}
    band = (f > 1) & (f < 20)
    row["coh_1_20Hz_trung_vi"] = float(np.median(coh[band]))
    row["gates"] = {k: {"ok": v[0], "info": v[1]} for k, v in freq_gates(row, row["coh_1_20Hz_trung_vi"]).items()}
    if p is not None:
        row["arx"], row["delay"] = to_arx(p, dt)
    if plot_to:
        np.savez_compressed(plot_to, f=f, G=G, coh=coh, mask=m, p=p if p is not None else np.zeros(4))
    return row


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ulog", required=True)
    ap.add_argument("--axis", type=int, default=0)
    ap.add_argument("--coh-min", type=float, default=0.2)
    a = ap.parse_args()
    path = glob.glob(a.ulog)[0]
    dt, u, w, info, z = P.load_ulog(path, a.axis)
    row = analyse(dt, u, w, z, f"{info['path']} axis{a.axis}", coh_min=a.coh_min)
    print(json.dumps(row, indent=1))
