"""Shared analysis code for the AE 541 Team 08 final report.

Everything here reads the measured logs in data/raw/ (never edited) and the
model parameters in models/. Paths are relative to the package root, so the
scripts run from any working directory.

Contents
  load_log()          rig log + load-cell zero-drift removal (port of rig_load.m)
  steady_steps()      steady throttle holds -> one row per step (port of rig_load.m)
  check_windows()     10 % propeller checks from the thrust-hold twin logs
  Model               steady motor-propeller model (port of motor_steady.m + calibrate_from_rig.m build())
  metrics()           R2, RMSE, MAE, max |e|, NRMSE -- the metrics of interim Table 5
"""
import csv
import json
import math
import os

import numpy as np
from scipy.optimize import brentq

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
RAW = os.path.join(ROOT, "data", "raw")
RUNS = os.path.join(RAW, "rig_runs")
PROC = os.path.join(ROOT, "data", "processed")
MODELS = os.path.join(ROOT, "models")
G = 9.80665


def _f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return float("nan")


# ---------------------------------------------------------------- logs
def read_csv(path):
    rows = list(csv.DictReader(open(path, newline="")))
    out = {}
    for k in rows[0]:
        col = [r[k] for r in rows]
        num = np.array([_f(v) for v in col])
        out[k] = num if np.isfinite(num).sum() >= max(1, 0.5 * sum(v not in ("", "nan") for v in col)) else np.array(col)
    return out


def load_log(name, sign=1.0):
    """Sweep log from tools/rig_sweep.py, sorted by arrival time, with the
    load-cell zero drift removed exactly as model/rig_load.m does: the zero is
    the median load-cell value over the last 2 s of every motor-stopped
    stretch (idle / zero / coast phases) after the last tare, interpolated in time.
    sign = -1 for logs recorded before HX_SIGN was set to -1 (30 Nov)."""
    L = read_csv(os.path.join(RUNS, name))
    ok = np.isfinite(L["seq"])
    L = {k: v[ok] for k, v in L.items()}
    o = np.argsort(L["wall_s"], kind="stable")
    L = {k: v[o] for k, v in L.items()}
    T = sign * L["T_g"]
    u, rpm, wall, phase = L["u"], L["rpm"], L["wall_s"], L["phase"]
    tn = np.nan_to_num(L.get("tare_n", np.zeros_like(u)), nan=0.0)
    stopped = (u < 0.02) & (~np.isfinite(rpm) | (rpm < 300)) & np.isfinite(T) & (tn == tn.max())
    cand = stopped & np.isin(phase, ["zero", "coast", "idle"])
    idx = np.flatnonzero(cand)
    tb, vb = [], []
    if idx.size:
        groups = np.split(idx, np.flatnonzero(np.diff(idx) > 1) + 1)
        for g in groups:
            g = g[wall[g] >= wall[g[-1]] - 2]
            if g.size >= 5:
                tb.append(wall[g].mean()); vb.append(np.median(T[g]))
    b = np.zeros_like(T)
    if len(tb) == 1:
        b[:] = vb[0]
    elif len(tb) > 1:
        b = np.interp(wall, tb, vb)
    b[tn != tn.max()] = 0
    L["T_raw"] = T
    L["T_g"] = T - b
    return L


def steady_steps(L, settle_s=3.0, u_targets=None):
    """One row per steady throttle hold (port of rig_load.m: first settle_s
    seconds dropped, rpm sd after removing a linear drift)."""
    rows = []
    sid = L["step_id"]
    for k in np.unique(sid[L["phase"] == "steady"]):
        m = (sid == k) & (L["phase"] == "steady")
        t = L["wall_s"][m] - L["wall_s"][m][0]
        keep = (t >= settle_s) & np.isfinite(L["rpm"][m]) & (L["rpm"][m] > 0)
        if keep.sum() < 10:
            continue
        r = {c: L[c][m][keep] for c in ("u_target", "u", "vb", "rho", "rpm", "T_g", "vib", "wall_s", "t_rig_s")}
        if u_targets is not None and round(float(r["u_target"].mean()), 3) not in u_targets:
            continue
        tt = r["wall_s"] - r["wall_s"][0]
        p = np.polyfit(tt, r["rpm"], 1)
        rows.append(dict(step_id=int(k), u_target=float(r["u_target"].mean()), u=float(r["u"].mean()),
                         Vb=float(np.nanmean(r["vb"])), rho=float(np.nanmean(r["rho"])),
                         rpm=float(r["rpm"].mean()), rpm_sd=float(np.std(r["rpm"] - np.polyval(p, tt), ddof=1)),
                         T_g=float(np.nanmean(r["T_g"])), T_sd=float(np.nanstd(r["T_g"], ddof=1)),
                         vib=float(np.nanmean(r["vib"])), n=int(keep.sum())))
    return rows


def check_windows(name, a0=1.5, a1=5.0, min_rpm=500):
    """10 % propeller checks from a tools/twin_dashboard.py log: one row per
    spin-up, averaged over the same assessment window the twin uses (a0-a1 s
    after the speed first exceeds min_rpm). Also returns the twin's own theta,
    i.e. the first finite theta it logged after the check."""
    L = read_csv(os.path.join(RUNS, name))
    t, rpm = L["wall_s"], L["rpm"]
    on = np.isfinite(rpm) & (rpm > min_rpm)
    out = []
    i = 0
    n = len(t)
    while i < n:
        if not on[i]:
            i += 1; continue
        j = i
        while j < n and on[j]:
            j += 1
        if t[j - 1] - t[i] >= a1:
            w = (t >= t[i] + a0) & (t <= t[i] + a1)
            th = L["theta"][i:j]; th = th[np.isfinite(th)]
            st = [s for s in L["status"][i:j] if s not in ("CHECKING", "LEARNING", "")]
            out.append(dict(file=name, t_start=float(t[i]), mode=str(L["mode"][i]),
                            u=float(np.nanmean(L["u_cmd"][w])), rpm=float(np.nanmean(rpm[w])),
                            T_g=float(np.nanmean(L["T_g"][w])), Vb=float(np.nanmean(L["vb"][w])),
                            vib=float(np.nanmean(L["vib"][w])), theta_twin=float(th[0]) if th.size else float("nan"),
                            status=st[0] if st else "", duration_s=float(t[j - 1] - t[i])))
        i = j
    return out


# ---------------------------------------------------------------- model
class Model:
    """Steady motor-propeller model, the same equations as model/motor_steady.m:
         kt (u Vb - ke w)/R_m = theta Q(w) + B_v w ,   Vb = measured terminal voltage (R_b = 0)
         T = theta CT(rpm) rho n^2 D^4 ,  Q = theta CP(rpm)/(2 pi) rho n^2 D^5
    CT and CP are the UIUC APC SF 10x4.7 static tables times (scale + slope (rpm-5000)/1000),
    re-gridded on 1500:250:9500 rpm and clamped at the ends (calibrate_from_rig.m build())."""

    def __init__(self, ke_fac=1.0, cp=(1.0, 0.0), ct=(1.0, 0.0), R_m=0.150, tables=None):
        tab = np.loadtxt(os.path.join(RAW, "literature", "prop_apcsf_10x4.7_static.csv"), delimiter=",", skiprows=1)
        Kv = 1100.0
        ke0 = 60 / (2 * math.pi * Kv)
        w0 = (10 - 1.0 * 0.150) / ke0
        self.B_v = ke0 * 1.0 / w0                     # datasheet no-load point, kept fixed
        self.ke = ke0 * ke_fac
        self.kt = self.ke
        self.R_m = R_m
        self.D = 0.254
        if tables is not None:                          # tables straight from a params json
            self.grid, self.CT, self.CP = (np.asarray(x, float) for x in tables)
        else:
            self.grid = np.arange(1500, 9501, 250, dtype=float)
            r = np.clip(self.grid, tab[0, 0], tab[-1, 0])
            base_ct, base_cp = np.interp(r, tab[:, 0], tab[:, 1]), np.interp(r, tab[:, 0], tab[:, 2])
            s = (self.grid - 5000) / 1000
            self.CT = base_ct * np.maximum(0.05, ct[0] + ct[1] * s)
            self.CP = base_cp * np.maximum(0.05, cp[0] + cp[1] * s)

    @classmethod
    def from_json(cls, path):
        C = json.load(open(path))
        m = cls(tables=(C["rpm_tab"], C["CT_tab"], C["CP_tab"]))
        m.ke = m.kt = C["ke"]
        m.B_v = C.get("B_v", m.B_v)
        return m

    def coeffs(self, rpm):
        r = np.clip(rpm, self.grid[0], self.grid[-1])
        return np.interp(r, self.grid, self.CT), np.interp(r, self.grid, self.CP)

    def Q(self, w, rho, theta=1.0):
        _, cp = self.coeffs(w * 60 / (2 * math.pi))
        return theta * cp / (2 * math.pi) * rho * (w / (2 * math.pi)) ** 2 * self.D ** 5

    def thrust_g(self, rpm, rho, theta=1.0):
        ct, _ = self.coeffs(rpm)
        return theta * ct * rho * (np.asarray(rpm) / 60) ** 2 * self.D ** 4 / G * 1000

    def rpm(self, u, Vb, rho, theta=1.0):
        if u <= 0:
            return 0.0
        f = lambda w: self.kt * (u * Vb - self.ke * w) / self.R_m - self.Q(w, rho, theta) - self.B_v * w
        return brentq(f, 0.0, u * Vb / self.ke) * 60 / (2 * math.pi)

    def theta_from_speed(self, u, Vb, rho, rpm):
        """Steady torque balance solved for theta: what a speed-only estimator
        (the EKF) must conclude from one steady point."""
        w = rpm * 2 * math.pi / 60
        i = max(0.0, (u * Vb - self.ke * w) / self.R_m)
        return (self.kt * i - self.B_v * w) / self.Q(w, rho, 1.0)


def deployed_model():
    """The calibrated model the twin actually ran with (models/params_calibrated.json, 1 Dec)."""
    return Model.from_json(os.path.join(MODELS, "params_calibrated.json"))


def metrics(y, yhat):
    """Interim Table 5 metrics: R2, RMSE, MAE, max |e|, NRMSE (% of the measured range)."""
    y, yhat = np.asarray(y, float), np.asarray(yhat, float)
    e = yhat - y
    rng = y.max() - y.min()
    r2 = 1 - np.sum(e ** 2) / np.sum((y - y.mean()) ** 2) if len(y) > 2 and rng > 0 else float("nan")
    return dict(n=len(y), R2=float(r2), RMSE=float(np.sqrt(np.mean(e ** 2))), MAE=float(np.mean(np.abs(e))),
                maxabs=float(np.max(np.abs(e))), NRMSE=float(100 * np.sqrt(np.mean(e ** 2)) / rng) if rng > 0 else float("nan"),
                bias=float(np.mean(e)))


def write_csv(path, rows):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        w.writeheader(); w.writerows(rows)
