"""
Pipeline chon gains PID vong rate (1 truc) cho PX4: ARX + RBF phan du (hybrid) + Bayesian Optimization co rang buoc.

Chay thu voi du lieu gia lap:   python tune/px4_hybrid_bo_tune.py
Chay voi log that:              python tune/px4_hybrid_bo_tune.py --ulog <file>.ulg --axis 0
                                (--axis 0/1/2 = roll/pitch/yaw; --baseline P I D de dat gains hien tai)
Tram goi qua pi_tune.py (log bay tay, phi cong tu danh can kich thich; bien cong cu = can dieu khien).

Nguyen tac: script CHI DE XUAT gains, khong bao gio tu ap. Mac dinh KHONG co cong bat buoc: moi cong chat luong du lieu
va ca truong hop toi uu cai thien it / Ms vuot nguong chi la CANH BAO kem theo, run() luon tra ve gains tot nhat tim duoc.
Dung --strict (hoac run(..., strict=True)) de bat buoc HET cac cong va dieu kien toi uu.

Phu thuoc: numpy scipy scikit-learn, pyulog (chi khi doc ULog)
"""
import argparse
import json
import os
import warnings
from dataclasses import dataclass, asdict

import numpy as np
from scipy.stats import norm
from sklearn.cluster import KMeans
from sklearn.gaussian_process import GaussianProcessRegressor
from sklearn.gaussian_process.kernels import Matern, ConstantKernel, WhiteKernel

warnings.filterwarnings("ignore")

DT_MAX_TUNE = 0.010      # log cham hon 100 Hz thi khong du de nhan dang/mo phong vong rate
HARD_GATES = ()   # mac dinh KHONG co cong bat buoc: moi cong chi la canh bao, run() luon dua de xuat (tru --strict / hard_gates)
MS_MAX = 2.0
MS_TARGET = 1.8          # nguong Ms NOI BO khi toi uu (de co bien an toan); cong kiem tra cuoi van la MS_MAX
ES_BUDGET = 400          # so lan danh gia cua ES: ~cung thoi gian chay voi BO 45 lan (moi lan danh gia ~1,7 ms, GP cua BO ~0,7 s)


@dataclass
class Cfg:
    """Tham so mo phong. dt LAY TU DU LIEU, khong hard-code."""
    dt: float
    delay: int = 2                 # tre (mau) cua mo hinh ARX; duoc chon lai trong select_delay()
    gyro_cutoff: float = 60.0      # IMU_GYRO_CUTOFF
    dgyro_cutoff: float = 20.0     # IMU_DGYRO_CUTOFF
    int_limit: float = 0.30        # gioi han tich phan (PX4 RateControl: _lim_int)
    umax: float = 1.0              # torque setpoint chuan hoa [-1, 1]
    sensor_noise: float = 0.0      # std nhieu gyro, uoc luong tu du lieu
    horizon_s: float = 0.75        # tam rollout da buoc (0,5-1 s)
    k_ff: float = 0.0              # MC_*RATE_FF


# ---------------------------------------------------------------- B0: du lieu
DELAY_S = 0.008      # tre that cua plant gia lap (s)


def true_plant_step(w, motor, u_d, dt):
    """'He thong that' gia lap (co phi tuyen + motor lag + tre). Chi dung de sinh du lieu va kiem chung."""
    motor += dt / 0.03 * (u_d - motor)                  # motor lag 30 ms
    acc = -3.0 * w + 220.0 * motor - 0.8 * w * abs(w)   # suy giam + phi tuyen
    return w + dt * acc, motor


def synthetic_log(dt=0.004, T=30.0, seed=0):
    rng = np.random.default_rng(seed)
    n, d = int(T / dt), int(round(DELAY_S / dt))
    t = np.arange(n) * dt
    f = 0.5 + (15 - 0.5) * t / T                         # chirp 0.5 -> 15 Hz, bien do nho (giong autotune)
    u = 0.08 * np.sin(2 * np.pi * np.cumsum(f) * dt) + 0.02 * rng.standard_normal(n)
    w = np.zeros(n)
    motor = 0.0
    for k in range(n - 1):
        w[k + 1], motor = true_plant_step(w[k], motor, u[k - d] if k >= d else 0.0, dt)
    w += 0.002 * rng.standard_normal(n)                  # nhieu cam bien
    return dt, u, w


def load_ulog(path, axis=0):
    """Doc ULog that -> (dt, u, w, info, z). z = can (manual_control_setpoint) lam bien cong cu cho IV. dt = trung vi khoang cach mau gyro (khong noi suy len tan so cao hon).
    Lay doan arm dai nhat, lien tuc (khong co lo > 1,5 dt). u (torque setpoint) duoc noi suy len luoi timestamp
    cua gyro; neu hai topic lech tan so > 10% thi canh bao."""
    from pyulog import ULog
    ds = {d.name: d.data for d in ULog(path).data_list}
    g, q, vs = ds["vehicle_angular_velocity"], ds["vehicle_torque_setpoint"], ds["vehicle_status"]
    armed = vs["timestamp"][vs["arming_state"] == 2]
    tg = g["timestamp"] * 1e-6
    m = (tg >= armed[0] * 1e-6) & (tg <= armed[-1] * 1e-6)
    tg, w = tg[m], g[f"xyz[{axis}]"][m]
    d0 = np.diff(tg)
    dt0 = float(np.median(d0))
    cuts = np.where(d0 > 0.1)[0] + 1                    # chi tach o khe ho that (>0,1 s); logger hay rot le 1 mau
    seg = max(np.split(np.arange(len(tg)), cuts), key=len)
    tg, w = tg[seg], w[seg]
    irregular = float(np.mean(np.diff(tg) > 1.5 * dt0))
    dt = 2.0 * dt0 if irregular > 0.2 else dt0          # log rot mau xen ke: ha mau, khong noi suy len tan so cao hon
    tgrid = np.arange(tg[0], tg[-1], dt)
    w = np.interp(tgrid, tg, w)
    tg = tgrid
    tq = q["timestamp"] * 1e-6
    dtq = float(np.median(np.diff(tq)))
    u = np.interp(tg, tq, q[f"xyz[{axis}]"])
    z = None                                            # bien cong cu: can dieu khien cua phi cong (ngoai sinh, khong di qua phan hoi)
    if "manual_control_setpoint" in ds:
        mc = ds["manual_control_setpoint"]
        z = np.interp(tg, mc["timestamp"] * 1e-6, mc[("roll", "pitch", "yaw")[axis]])
    info = {"path": os.path.basename(path), "axis": axis, "duration_s": float(tg[-1] - tg[0]),
            "dt_gyro": dt, "dt_torque": dtq, "rate_mismatch": abs(dtq - dt) / dt > 0.10}
    info["co_cong_cu"] = z is not None
    return dt, u, w, info, z


def estimate_noise(w):
    """Nhieu trang tu sai phan bac 2 (khu thanh phan cham): var(w[k+1]-2w[k]+w[k-1]) = 6 sigma^2."""
    return float(np.std(w[2:] - 2 * w[1:-1] + w[:-2]) / np.sqrt(6))


# ------------------------------------------------- B1: ARX tuyen tinh (batch LS)
def arx_regressors(u, w, d):
    idx = np.arange(d + 2, len(w) - 1)
    Phi = np.column_stack([w[idx], w[idx - 1], u[idx - d], u[idx - d - 1]])
    return idx, Phi, w[idx + 1]


IV_LAGS = tuple(range(0, 61, 4))                        # tre cua bien cong cu: 0..~220 ms (267 Hz)


def iv_instruments(z, idx):
    return np.column_stack([z[idx - j] for j in IV_LAGS])


def fit_arx(u, w, d, z=None):
    """z=None: binh phuong toi thieu thuong (OLS, lech khi vong kin). z cho truoc: 2SLS voi bien cong cu z tre
    (can nguoi bay): z tuong quan voi u va w nhung khong tuong quan voi nhieu do/cam bien -> het lech vong kin."""
    idx, Phi, y = arx_regressors(u, w, d)
    if z is None:
        return np.linalg.lstsq(Phi, y, rcond=None)[0]
    ok = idx >= max(IV_LAGS)
    Z, Phi, y = iv_instruments(z, idx[ok]), Phi[ok], y[ok]
    Phi_hat = Z @ np.linalg.lstsq(Z, Phi, rcond=None)[0]   # giai doan 1
    return np.linalg.lstsq(Phi_hat, y, rcond=None)[0]       # giai doan 2


def iv_strength(u, w, d, z):
    """R^2 giai doan 1 cua u[k-d] theo cac tre cua z: cong cu yeu (< 0,05) thi IV khong tin cay."""
    idx = np.arange(max(IV_LAGS), len(w) - 1)
    Z = iv_instruments(z, idx)
    t = u[idx - d]
    fit = Z @ np.linalg.lstsq(Z, t, rcond=None)[0]
    return float(1 - np.var(t - fit) / (np.var(t) + 1e-12))


# ------------------------------------------------- B2: RBF cho phan du
class RBFResidual:
    def __init__(self, n_centers=25, ridge=1e-3):
        self.nc, self.ridge = n_centers, ridge

    def _feat(self, X):
        Z = (X - self.mu) / self.sd
        d2 = ((Z[:, None, :] - self.C[None]) ** 2).sum(-1)
        return np.exp(-d2 / (2 * self.s ** 2))

    def fit(self, X, r):
        self.mu, self.sd = X.mean(0), X.std(0) + 1e-9
        Z = (X - self.mu) / self.sd
        self.C = KMeans(self.nc, n_init=5, random_state=0).fit(Z).cluster_centers_
        dc = np.linalg.norm(self.C[:, None] - self.C[None], axis=-1)
        self.s = np.mean(np.sort(dc, 1)[:, 1])          # do rong ~ khoang cach tam lan can
        H = self._feat(X)
        self.W = np.linalg.solve(H.T @ H + self.ridge * np.eye(self.nc), H.T @ r)
        return self

    def predict(self, X):
        """X: (N, 2) -> (N,)"""
        return self._feat(np.atleast_2d(X)) @ self.W


class Model:
    """w[k+1] = ARX(theta, d) + RBF([w[k], u[k-d]]) (rbf co the None)."""
    def __init__(self, theta, d, rbf=None):
        self.theta, self.d, self.rbf = np.asarray(theta, float), d, rbf

    def with_theta(self, theta, d=None):
        return Model(theta, self.d if d is None else d, None)   # ban nhieu tham so: chi phan tuyen tinh

    def step(self, w0, w1, ud0, ud1):
        """Dung chung cho vec-to (mang) va vo huong. w0=w[k], w1=w[k-1], ud0=u[k-d], ud1=u[k-d-1]."""
        a1, a2, b1, b2 = self.theta
        out = a1 * w0 + a2 * w1 + b1 * ud0 + b2 * ud1
        if self.rbf is not None:
            out = out + self.rbf.predict(np.column_stack([np.atleast_1d(w0), np.atleast_1d(ud0)])).reshape(np.shape(out))
        return out


def fit_hybrid(u, w, d, use_rbf=True, z=None):
    theta = fit_arx(u, w, d, z)
    if not use_rbf:
        return Model(theta, d)
    idx, Phi, y = arx_regressors(u, w, d)
    X = np.column_stack([w[idx], u[idx - d]])
    return Model(theta, d, RBFResidual().fit(X, y - Phi @ theta))


# ------------------------------------------ danh gia: 1 buoc va rollout nhieu buoc
def one_step_rmse(model, u, w):
    d = model.d
    idx, _, y = arx_regressors(u, w, d)
    pred = model.step(w[idx], w[idx - 1], u[idx - d], u[idx - d - 1])
    return float(np.sqrt(np.mean((y - pred) ** 2)))


def rollout_metrics(model, u, w, dt, horizon_s):
    """Tu do-chay (free-run) H buoc tu nhieu diem bat dau, dung u thuc. Tra ve (rmse, rmse_persistence, skill).
    skill = 1 - rmse/rmse_persistence (persistence: giu nguyen w tai diem bat dau)."""
    d = model.d
    H = max(2, int(round(horizon_s / dt)))
    first, last = d + 2, len(w) - 1 - H
    if last <= first:
        return np.nan, np.nan, np.nan
    s = np.arange(first, last, max(1, H // 4))
    w0, w1 = w[s].copy(), w[s - 1].copy()
    se = sp = 0.0
    for h in range(H):
        k = s + h
        wn = model.step(w0, w1, u[k - d], u[k - d - 1])
        tgt = w[k + 1]
        se += np.sum((tgt - wn) ** 2)
        sp += np.sum((tgt - w[s]) ** 2)
        w1, w0 = w0, wn
    n = len(s) * H
    rm, rp = float(np.sqrt(se / n)), float(np.sqrt(sp / n))
    return rm, rp, 1.0 - rm / rp


def select_delay(u, w, dt, horizon_s, candidates=(0, 1, 2, 3, 4), z=None):
    """Chon tre theo rollout tren tap validation (chi ARX)."""
    best = None
    for d in candidates:
        rm, _, _ = rollout_metrics(Model(fit_arx(u, w, d, z), d), u, w, dt, horizon_s)
        if np.isfinite(rm) and (best is None or rm < best[0]):
            best = (rm, d)
    return best[1]


# ------------------------------- B3: mo phong vong kin theo cau truc PID cua PX4 (RateControl)
def lpf_alpha(dt, fc):
    if fc <= 0:                                          # PX4: cutoff = 0 -> khong loc
        return 1.0
    return dt / (dt + 1.0 / (2 * np.pi * fc))


def simulate_rate_loop(step_fn, gains, cfg, T=1.5, sp=3.0, seed=1):
    """PID song song nhu PX4: u = Kp*e + I - Kd*d(gyro_loc)/dt + Kff*sp.
    - gyro qua LPF gyro_cutoff; D lay tren gia toc goc da qua LPF dgyro_cutoff (D tren phep do, khong tren sai so)
    - tich phan co gioi han +-int_limit va ngung tich luy khi bao hoa theo huong lam xau them
    - dau ra bao hoa +-umax; nhieu gyro (sensor_noise) duoc them de phat D qua lon."""
    Kp, Ki, Kd = gains
    dt = cfg.dt
    n = int(T / dt)
    noise = np.random.default_rng(seed).standard_normal(n) * cfg.sensor_noise
    ag, ad = lpf_alpha(dt, cfg.gyro_cutoff), lpf_alpha(dt, cfg.dgyro_cutoff)
    w, u = np.zeros(n), np.zeros(n)
    wf = acc = integ = 0.0
    for k in range(n - 1):
        wf_new = wf + ag * (w[k] + noise[k] - wf)
        acc += ad * ((wf_new - wf) / dt - acc) if k > 0 else 0.0
        wf = wf_new
        e = sp - wf
        u_raw = Kp * e + integ - Kd * acc + cfg.k_ff * sp
        sat_hi, sat_lo = u_raw > cfg.umax and e > 0, u_raw < -cfg.umax and e < 0
        if not (sat_hi or sat_lo):
            integ = float(np.clip(integ + Ki * e * dt, -cfg.int_limit, cfg.int_limit))
        u[k] = np.clip(Kp * e + integ - Kd * acc + cfg.k_ff * sp, -cfg.umax, cfg.umax)
        w[k + 1] = step_fn(w, u, k)
    return w, u


def model_step_fn(model):
    d = model.d
    def f(w, u, k):
        if k < d + 2:
            return w[k] if k == 0 else float(model.step(w[k], w[k - 1], 0.0 if k - d < 0 else u[k - d],
                                                        0.0 if k - d - 1 < 0 else u[k - d - 1]))
        return float(model.step(w[k], w[k - 1], u[k - d], u[k - d - 1]))
    return f


def true_step_fn(dt):
    d, state = int(round(DELAY_S / dt)), {"motor": 0.0}
    def f(w, u, k):
        wn, state["motor"] = true_plant_step(w[k], state["motor"], u[k - d] if k >= d else 0.0, dt)
        return wn
    return f


# ---------------------------------- B4: chi phi + rang buoc (Ms manh tren +-20% tham so)
def perturbed_models(model, scale=0.2):
    """Luoi nhieu: he so b x(1+-scale), hang so thoi gian (cuc) x(1+-scale), tre +0/+1 mau. Chi phan tuyen tinh."""
    a1, a2, b1, b2 = model.theta
    poles = np.roots([1.0, -a1, -a2]).astype(complex)
    out = []
    for tau in (1 / (1 + scale), 1.0, 1 / (1 - scale)):            # p -> p**m, m<1 => cham hon
        pp = poles ** tau
        na1, na2 = float(np.real(pp.sum())), float(-np.real(np.prod(pp)))
        for gb in (1 - scale, 1.0, 1 + scale):
            for extra in (0, 1):
                out.append(Model([na1, na2, gb * b1, gb * b2], model.d + extra))
    return out


def sensitivity_peak(model, gains, cfg):
    a1, a2, b1, b2 = model.theta
    Kp, Ki, Kd = gains
    dt = cfg.dt
    om = np.logspace(0, np.log10(np.pi / dt * 0.9), 400)
    z1 = np.exp(-1j * om * dt)                                       # z^-1
    G = (b1 + b2 * z1) * z1 ** (model.d + 1) / (1 - a1 * z1 - a2 * z1 ** 2)
    ag, ad = lpf_alpha(dt, cfg.gyro_cutoff), lpf_alpha(dt, cfg.dgyro_cutoff)
    Fg, Fd = ag / (1 - (1 - ag) * z1), ad / (1 - (1 - ad) * z1)
    C = Kp + Ki * dt / (1 - z1) + Kd * (1 - z1) / dt * Fd
    return float(np.max(np.abs(1 / (1 + G * Fg * C))))


def robust_ms(model, gains, cfg):
    return max(sensitivity_peak(m, gains, cfg) for m in perturbed_models(model))


COST_W0 = dict(itae=1.0, os=2.0, os_free=0.0, sat=5.0, jit=0.5)      # trong so mac dinh (hanh vi cu)


def cost(step_fn, gains, cfg, ms, sp=3.0, ms_max=MS_MAX, w=None):
    wv, u = simulate_rate_loop(step_fn, gains, cfg, sp=sp)
    if not np.all(np.isfinite(wv)) or np.max(np.abs(wv)) > 50:
        return 1e3
    t = np.arange(len(wv)) * cfg.dt
    itae = np.sum(t * np.abs(sp - wv)) * cfg.dt
    overshoot = max(0.0, np.max(wv) - sp) / sp
    sat = np.mean(np.abs(u) >= 0.999 * cfg.umax)
    jitter = float(np.std(np.diff(u)))                               # nhieu motor do D/nhieu gyro
    c = COST_W0 if w is None else w
    j = c["itae"] * itae + c["os"] * max(0.0, overshoot - c["os_free"]) + c["sat"] * sat + c["jit"] * jitter
    if ms > ms_max:
        j += 5.0 * (ms - ms_max)                                     # phat mem de GP van hoc duoc
    return float(j)


# ------------------------------------------------------- B5: BO (EI) tren log-gains
def bayes_opt(f, bounds, x0=None, n_init=10, n_iter=35, seed=0):
    r = np.random.default_rng(seed)
    lo, hi = np.log(bounds[:, 0]), np.log(bounds[:, 1])
    X = r.uniform(lo, hi, (n_init, len(lo)))
    if x0 is not None:
        X[0] = np.log(x0)                                            # luon co gains hien tai trong tap khoi tao
    Y = np.array([f(np.exp(x)) for x in X])
    gp = GaussianProcessRegressor(
        ConstantKernel() * Matern(length_scale=np.ones(len(lo)), nu=2.5) + WhiteKernel(1e-4),
        normalize_y=True, n_restarts_optimizer=3, random_state=seed)
    for _ in range(n_iter):
        gp.fit(X, Y)
        cand = r.uniform(lo, hi, (4000, len(lo)))
        mu, sd = gp.predict(cand, return_std=True)
        z = (Y.min() - mu) / (sd + 1e-9)
        ei = (Y.min() - mu) * norm.cdf(z) + sd * norm.pdf(z)
        xn = cand[np.argmax(ei)]
        X, Y = np.vstack([X, xn]), np.append(Y, f(np.exp(xn)))
    i = np.argmin(Y)
    return np.exp(X[i]), float(Y[i]), Y


# --------------------------------------- B5': (1+lambda)-ES, luat thanh cong 1/5 (bo toi uu mac dinh)
def es_opt(f, bounds, x0, budget=45, lam=4, sigma0=0.5, seed=0):
    """(1+lam)-ES trong khong gian log-gains. Bat dau tu gains hien tai x0 (duoc danh gia dau tien, nen khong bao gio tra ve
    nghiem co chi phi mo hinh cao hon gains hien tai). Moi the he sinh `lam` con bang nhieu Gauss; con tot hon thi thay cha.
    Luat 1/5: ti le con thanh cong > 1/5 thi tang sigma x1,22, nguoc lai giam x0,82. Dung khi het `budget` lan danh gia.
    Tra ve (gains tot nhat, chi phi, lich su chi phi tot nhat theo tung lan danh gia) giong bayes_opt.
    Thuc nghiem (Muc 4.6): ngang BO ve chat luong nghiem va nhanh hon ~10 lan o ba bien moi truc."""
    r = np.random.default_rng(seed)
    lo, hi = np.log(bounds[:, 0]), np.log(bounds[:, 1])
    x = np.clip(np.log(x0), lo, hi)
    fx = float(f(np.exp(x)))
    hist, n, sigma = [fx], 1, sigma0
    while n < budget:
        succ = tried = 0
        for _ in range(min(lam, budget - n)):
            y = np.clip(x + sigma * r.standard_normal(len(x)), lo, hi)
            fy = float(f(np.exp(y)))
            n, tried = n + 1, tried + 1
            if fy < fx:
                x, fx, succ = y, fy, succ + 1
            hist.append(fx)
        sigma *= 1.22 if succ / max(tried, 1) > 0.2 else 0.82
    return np.exp(x), fx, np.array(hist)


# ---------------------------------------------------------------- gate va quy trinh chinh
def split3(n, fr=(0.6, 0.2)):
    a, b = int(fr[0] * n), int((fr[0] + fr[1]) * n)
    return slice(0, a), slice(a, b), slice(b, None)


def data_gates(dt, u, w, info=None):
    g = {}
    g["dt<=10ms"] = (dt <= DT_MAX_TUNE, f"dt={dt*1e3:.1f} ms ({1/dt:.0f} Hz)")
    g["du_dai>=30s"] = (len(w) * dt >= 30, f"{len(w)*dt:.0f} s")
    g["kich_thich"] = (np.std(u) > 0.01, f"std(u)={np.std(u):.4f}")
    Phi = np.column_stack([w[2:-1], w[1:-2], u[2:-1], u[1:-2]])
    cond = np.linalg.cond((Phi - Phi.mean(0)) / (Phi.std(0) + 1e-12))
    g["dieu_kien_ARX"] = (cond < 1e3, f"cond(Phi)={cond:.0f}")
    if info and info.get("rate_mismatch"):
        g["torque_cung_tan_so"] = (False, f"dt_torque={info['dt_torque']*1e3:.1f} ms != dt_gyro")
    return g


def run(dt, u, w, baseline, label, n_iter=35, true_plant=False, extra_info=None, z=None, prefit=None, extra_gates=None, optimizer="es", es_budget=ES_BUDGET, ms_target=MS_TARGET, cfg_kw=None, lo_mult=(0.25, 0.25, 0.25), ms_check=MS_MAX, grid="robust", cost_w=None, base_ms_gate=3.0, strict=False, hard_gates=HARD_GATES):
    cfg = Cfg(dt=dt, sensor_noise=estimate_noise(w), **(cfg_kw or {}))
    gates = data_gates(dt, u, w, extra_info)
    tr, va, te = split3(len(w))
    report = {"label": label, "cfg": asdict(cfg), "baseline": list(map(float, baseline))}

    if prefit is not None:                               # mo hinh da nhan dang o mien tan so (freq_id.py): (theta, d)
        cfg.delay = prefit[1]
    else:
        cfg.delay = select_delay(u[va], w[va], dt, cfg.horizon_s, z=None if z is None else z[va]) if len(w[va]) > 50 else cfg.delay
    if prefit is not None:
        arx = hyb = Model(prefit[0], prefit[1])
    else:
        arx = fit_hybrid(u[tr], w[tr], cfg.delay, use_rbf=False, z=None if z is None else z[tr])
        hyb = fit_hybrid(u[tr], w[tr], cfg.delay, use_rbf=True, z=None if z is None else z[tr])

    res = {}
    for nm, m in (("ARX", arx), ("ARX+RBF", hyb)):
        res[nm] = {"1buoc_test": one_step_rmse(m, u[te], w[te]),
                   "rollout_val": rollout_metrics(m, u[va], w[va], dt, cfg.horizon_s),
                   "rollout_test": rollout_metrics(m, u[te], w[te], dt, cfg.horizon_s)}
    # chi giu RBF neu rollout cai thien tren VALIDATION (>3%); bao cao tren TEST
    keep_rbf = res["ARX+RBF"]["rollout_val"][0] < 0.97 * res["ARX"]["rollout_val"][0]
    if prefit is not None:
        keep_rbf = False
    if keep_rbf:                                        # phai cai thien o CA HAI nua cua tap validation (chong overfit)
        vu, vw = u[va], w[va]
        h = len(vw) // 2
        for sl in (slice(0, h), slice(h, None)):
            ra = rollout_metrics(arx, vu[sl], vw[sl], dt, cfg.horizon_s)[0]
            rh = rollout_metrics(hyb, vu[sl], vw[sl], dt, cfg.horizon_s)[0]
            if not (np.isfinite(ra) and np.isfinite(rh) and rh < 0.97 * ra):
                keep_rbf = False
    model = hyb if keep_rbf else arx
    if z is not None:
        r2 = iv_strength(u[tr], w[tr], cfg.delay, z[tr])
        gates["cong_cu_manh>=0.05"] = (bool(r2 >= 0.05), f"R2 giai doan 1={r2:.3f} (IV, bien cong cu z)")
    skill = res["ARX+RBF" if keep_rbf else "ARX"]["rollout_test"][2]
    if prefit is None:
        gates["rollout_skill>=0.3"] = (bool(np.isfinite(skill) and skill >= 0.3), f"skill_test={skill:.2f}")
    if extra_gates:
        gates.update(extra_gates)

    print(f"[{label}] dt={dt*1e3:.1f} ms  delay={cfg.delay} mau  noise~{cfg.sensor_noise:.4f}  ARX theta={np.round(arx.theta, 4)}")
    for nm, r in res.items():
        print(f"  {nm:8s} RMSE 1-buoc(test)={r['1buoc_test']:.5f}  rollout {cfg.horizon_s}s: "
              f"val={r['rollout_val'][0]:.4f} test={r['rollout_test'][0]:.4f} (persist {r['rollout_test'][1]:.4f}, skill {r['rollout_test'][2]:.2f})")
    print(f"  Giu RBF: {'CO' if keep_rbf else 'KHONG (rollout validation khong cai thien)'}")
    report.update({"models": {k: {kk: (list(vv) if isinstance(vv, tuple) else vv) for kk, vv in v.items()} for k, v in res.items()},
                   "keep_rbf": bool(keep_rbf), "arx_theta": arx.theta.tolist()})

    # cong tinh hop ly vat ly cua mo hinh (log vong kin hay cho he so b vo ly)
    b1, b2 = model.theta[2], model.theta[3]
    gates["dau_he_so_b>0"] = (bool(b1 + b2 > 0), f"b1+b2={b1 + b2:+.3f}")
    gates["b_khong_trieu_tieu"] = (bool(abs(b1 + b2) >= 0.3 * max(abs(b1), abs(b2))), f"b1={b1:+.3f} b2={b2:+.3f}")
    base0 = np.asarray(baseline, float)
    ms0 = sensitivity_peak(model, base0, cfg)
    gates["khop_baseline_da_bay"] = (bool(ms0 <= base_ms_gate), f"Ms danh dinh cua baseline theo mo hinh={ms0:.1f} (baseline da bay on dinh)")
    ok_data = all(v[0] for v in gates.values())
    ok_bat_buoc = all(gates[k][0] for k in hard_gates if k in gates)        # chi cac cong bat buoc moi chan viec toi uu
    for k, (ok, msg) in gates.items():
        loai = "BAT BUOC" if (strict or k in hard_gates) else "canh bao"
        print(f"  gate {k:20s} {'DAT ' if ok else 'KHONG'}  [{loai}]  {msg}")
    report["gates"] = {k: {"ok": bool(v[0]), "info": v[1], "bat_buoc": bool(strict or k in hard_gates)} for k, v in gates.items()}
    report["che_do_cong"] = "strict" if strict else "canh_bao"
    report["canh_bao_chat_luong_du_lieu"] = (not ok_data)
    ok_can_de_tiep_tuc = ok_data if strict else ok_bat_buoc
    if not ok_can_de_tiep_tuc:
        if strict:
            print("  => KHONG DE XUAT GAINS: du lieu chua dat het cong (che do --strict).")
        else:
            print(f"  => KHONG DE XUAT GAINS: cong bat buoc khong dat: {[k for k in hard_gates if k in gates and not gates[k][0]]}.")
        report["verdict"] = "khong_de_xuat"
        return report
    if not ok_data:
        print("  CANH BAO: mot so cong chat luong du lieu KHONG dat (xem report['gates'], cot 'bat_buoc': false)."
              " Ket qua ben duoi CHI THAM KHAO -- nguoi dung xem va tu quyet dinh co dung de xuat nay khong.")

    step = model_step_fn(model)
    base = np.asarray(baseline, float)
    bounds = np.column_stack([base * np.asarray(lo_mult, float), base * 4.0])      # lo_mult: can duoi theo he so (mac dinh 0,25 cho ca ba)
    rm = (lambda g: robust_ms(model, g, cfg)) if grid == "robust" else (lambda g: sensitivity_peak(model, g, cfg))     # grid="nominal": chi mo hinh danh dinh
    if ms_check == "baseline":                                                  # tieu chi tuong doi: khong kem he so mac dinh ve do ben (cung luoi)
        ms_check = rm(base); ms_target = 0.9 * ms_check
    f = lambda g: cost(step, g, cfg, rm(g), ms_max=ms_target, w=cost_w)
    report["tieu_chi_Ms"] = dict(grid=grid, nguong_kiem_tra=float(ms_check), nguong_noi_bo=float(ms_target))
    if optimizer == "bo":
        g_opt, j_opt, _ = bayes_opt(f, bounds, x0=base, n_iter=n_iter)      # 10 diem khoi tao + n_iter
    else:
        g_opt, j_opt, _ = es_opt(f, bounds, base, budget=es_budget)         # cung THOI GIAN CHAY voi BO (Muc 4.6)
    report["optimizer"] = optimizer

    # kiem chung: ban nhieu +-20% (ARX tuyen tinh), chi phi xau nhat; plant that gia lap neu co
    pert = perturbed_models(model) if grid == "robust" else [model]
    def worst(g):
        return max(cost(model_step_fn(m), g, cfg, sensitivity_peak(m, g, cfg), ms_max=ms_check, w=cost_w) for m in pert)
    rows = {}
    for nm, g in (("baseline", base), ("BO", g_opt)):
        ms = rm(g)
        row = {"gains": g.tolist(), "Ms_manh": ms, "cost_model": cost(step, g, cfg, ms, ms_max=ms_check, w=cost_w), "cost_xau_nhat": worst(g)}
        if true_plant:
            wt, _ = simulate_rate_loop(true_step_fn(dt), g, cfg)
            row["cost_plant_that"] = cost(true_step_fn(dt), g, cfg, ms)
            row["overshoot_%"] = float(max(0, wt.max() - 3.0) / 3.0 * 100)
        rows[nm] = row
        print(f"  {(optimizer.upper() if nm == 'BO' else nm):8s} gains={np.round(g, 4)} Ms_manh={ms:.2f} cost_model={row['cost_model']:.3f} "
              f"cost_xau_nhat={row['cost_xau_nhat']:.3f}" + (f" cost_plant_that={row['cost_plant_that']:.3f} overshoot={row['overshoot_%']:.1f}%" if true_plant else ""))
    c0, c1 = rows["baseline"]["cost_xau_nhat"], rows["BO"]["cost_xau_nhat"]
    better = c1 < 0.95 * c0
    feasible = rows["BO"]["Ms_manh"] <= ms_check + 1e-9
    report["ket_qua"] = rows
    canh_bao_tu = []
    if not better:
        canh_bao_tu.append(f"cai thien chi phi xau nhat chi {(1 - c1 / c0) * 100:.1f}% (< 5%)" if np.isfinite(c0) and c0 > 0
                           else "khong so sanh duoc chi phi voi baseline")
    if not feasible:
        canh_bao_tu.append(f"Ms manh={rows['BO']['Ms_manh']:.2f} > {ms_check:.2f}: bien do ben thap")
    report["canh_bao_toi_uu"] = canh_bao_tu
    if strict and canh_bao_tu:
        report["verdict"] = "khong_de_xuat"
        print(f"  => KHONG DE XUAT (--strict): {'; '.join(canh_bao_tu)}.")
        return report
    report["verdict"] = "de_xuat"                              # mac dinh: luon dua gains tot nhat tim duoc, kem canh bao
    print(f"  => DE XUAT (chua bay): gains {np.round(g_opt, 4)}. Bay thu o do cao an toan, san sang hoan nguyen ve baseline." +
          (f" CANH BAO toi uu: {'; '.join(canh_bao_tu)}." if canh_bao_tu else "") +
          (" CANH BAO: mot so cong chat luong du lieu KHONG dat, xem report['gates']." if not ok_data else ""))
    return report


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--ulog")
    ap.add_argument("--axis", type=int, default=0)
    ap.add_argument("--baseline", type=float, nargs=3, default=None, metavar=("P", "I", "D"), help="mac dinh 0.15 0.20 0.003")
    ap.add_argument("--dt", type=float, default=0.004, help="chi cho du lieu gia lap")
    ap.add_argument("--iters", type=int, default=35, help="chi cho BO: ngan sach = iters + 10 lan danh gia")
    ap.add_argument("--es-budget", type=int, default=ES_BUDGET, help="chi cho ES: so lan danh gia ham chi phi")
    ap.add_argument("--optimizer", choices=["es", "bo"], default="es", help="es = (1+4)-ES (mac dinh); bo = Bayesian Optimization")
    ap.add_argument("--no-iv", action="store_true", help="tat bien cong cu, dung OLS")
    ap.add_argument("--strict", action="store_true", help="phai dat HET cong va dieu kien toi uu moi de xuat (mac dinh: moi cong chi canh bao, luon de xuat)")
    a = ap.parse_args()
    if a.ulog:
        dt, u, w, info, z = load_ulog(a.ulog, a.axis)
        baseline = a.baseline or [0.15, 0.20, 0.003]
        if a.no_iv:
            z = None
        rep = run(dt, u, w, baseline, f"{info['path']} axis{a.axis}", a.iters, False, info, z, optimizer=a.optimizer, es_budget=a.es_budget, strict=a.strict)
        tag = os.path.splitext(info["path"])[0] + f"_axis{a.axis}"
    else:
        dt, u, w = synthetic_log(a.dt)
        rep = run(dt, u, w, a.baseline or [0.15, 0.20, 0.003], "synthetic", a.iters, True, optimizer=a.optimizer, es_budget=a.es_budget, strict=a.strict)
        tag = "synthetic"
    os.makedirs("results", exist_ok=True)
    out = os.path.join("results", f"tune_{tag}.json")
    with open(out, "w") as fh:
        json.dump(rep, fh, indent=1, default=float)
    print("Ghi:", out)
