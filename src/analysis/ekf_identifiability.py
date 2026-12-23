"""Is the propeller health theta identifiable, or is it confused with Kv, R_m or
table error?  (answers interim feedback item 3)

    python src/analysis/ekf_identifiability.py

1. Runs the speed-only EKF of model/MotorEKF.m (exact Python port) on measured
   healthy-propeller data, once with the deployed calibrated parameters and then
   with deliberately wrong Kv (+-5 %), R_m (+-20 %) and CP table (+-10 %).
2. Repeats the same parameter errors for the thrust-based estimator the final
   twin uses, theta_T = T_meas / T_model(rpm), which contains no motor parameter.
3. Steady-state sensitivity d(theta)/d(parameter) of both estimators at 10-40 %.
Outputs: data/processed/ekf_identifiability.csv, models/identifiability.json
"""
import copy
import json
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(__file__))
from twinlib import MODELS, PROC, deployed_model, load_log, steady_steps, write_csv  # noqa: E402


class MotorEKF:
    """Port of model/MotorEKF.m (x = [w, theta], y = w; quasi-steady current; RK4 5 ms; Joseph form)."""

    def __init__(self, m, rpm_noise_sd=5.0):
        self.m = m
        self.x = np.array([0.0, 1.0])
        self.P = np.diag([10.0 ** 2, 0.05 ** 2])
        self.Qw = np.diag([2.0 ** 2, 1e-3 ** 2])
        self.R = (rpm_noise_sd * 2 * math.pi / 60) ** 2

    def _dw(self, w, th, u, Vb, rho):
        m = self.m
        i = max(0.0, (u * Vb - m.ke * w) / m.R_m)
        return (m.kt * i - m.Q(w, rho, th) - m.B_v * w) / m.J_r

    def _prop(self, x, dt, u, Vb, rho):
        nsub = max(1, math.ceil(dt / 0.005)); h = dt / nsub; w, th = x
        for _ in range(nsub):
            k1 = self._dw(w, th, u, Vb, rho); k2 = self._dw(w + h / 2 * k1, th, u, Vb, rho)
            k3 = self._dw(w + h / 2 * k2, th, u, Vb, rho); k4 = self._dw(w + h * k3, th, u, Vb, rho)
            w = max(0.0, w + h / 6 * (k1 + 2 * k2 + 2 * k3 + k4))
        return np.array([w, th])

    def step(self, dt, u, Vb, rho, rpm):
        f = lambda x: self._prop(x, dt, u, Vb, rho)
        xp = f(self.x)
        F = np.zeros((2, 2)); d = [max(1e-3 * abs(self.x[0]), 1e-2), 1e-4]
        for j in range(2):
            xd = self.x.copy(); xd[j] += d[j]; F[:, j] = (f(xd) - xp) / d[j]
        Pp = F @ self.P @ F.T + self.Qw * (dt / 0.05)
        H = np.array([[1.0, 0.0]])
        if np.isfinite(rpm):
            y = rpm * 2 * math.pi / 60
            S = (H @ Pp @ H.T)[0, 0] + self.R
            K = (Pp @ H.T / S).ravel()
            self.x = xp + K * (y - xp[0])
            I = np.eye(2) - np.outer(K, H)
            self.P = I @ Pp @ I.T + self.R * np.outer(K, K)
        else:
            self.x, self.P = xp, Pp
        self.x[0] = max(self.x[0], 0.0); self.x[1] = min(max(self.x[1], 0.3), 1.6)
        return self.x[1]


def perturbed(base, kv=1.0, rm=1.0, cp=1.0):
    m = copy.deepcopy(base)
    m.ke = base.ke / kv; m.kt = m.ke           # Kv x kv  ->  ke / kv
    m.R_m = base.R_m * rm
    m.CP = base.CP * cp
    m.J_r = 3.990157161021107e-05
    return m


CASES = [("calibrated", 1, 1, 1), ("Kv +5 %", 1.05, 1, 1), ("Kv -5 %", 0.95, 1, 1),
         ("R_m +20 %", 1, 1.2, 1), ("R_m -20 %", 1, 0.8, 1), ("CP +10 %", 1, 1, 1.1), ("CP -10 %", 1, 1, 0.9)]


def main():
    base = deployed_model()
    base.J_r = 3.990157161021107e-05
    L = load_log("20261201_110827_sweep.csv")
    t, u, vb, rho, rpm, ph = L["t_rig_s"], L["u"], L["vb"], L["rho"], L["rpm"], L["phase"]
    steady = steady_steps(L)
    rows, summary = [], {}
    for name, kv, rm, cp in CASES:
        m = perturbed(base, kv, rm, cp)
        ekf = MotorEKF(m)
        ths = np.full(len(t), np.nan)
        for k in range(1, len(t)):
            dt = min(max(t[k] - t[k - 1], 0.01), 0.2)
            r = rpm[k] if (u[k] > 0.02 or (np.isfinite(rpm[k]) and rpm[k] > 0)) else np.nan
            ths[k] = ekf.step(dt, u[k], vb[k] if np.isfinite(vb[k]) else 12.4, rho[k] if np.isfinite(rho[k]) else 1.182, r)
        per_level = {}
        for s in steady:
            sel = (L["step_id"] == s["step_id"]) & (ph == "steady")
            per_level.setdefault(round(s["u_target"], 1), []).append(float(ths[sel][-1]))
        # thrust-based estimator at the same steps: depends on CT only, not on Kv / R_m / CP
        th_T = [s["T_g"] / float(m.thrust_g(s["rpm"], s["rho"])) for s in steady]
        summary[name] = dict(ekf_theta_end_of_step={str(k): float(np.mean(v)) for k, v in sorted(per_level.items())},
                             thrustbased_theta_mean=float(np.mean(th_T)))
        for k in range(0, len(t), 4):
            rows.append(dict(case=name, t=float(t[k] - t[0]), u=float(u[k]), rpm=float(rpm[k]), theta_ekf=float(ths[k])))
        print(f"{name:11s} EKF theta per throttle", {k: round(np.mean(v), 3) for k, v in sorted(per_level.items())},
              "| thrust-based", round(np.mean(th_T), 3))
    # steady sensitivities (finite differences) at the training steps and at 10 %
    sens = {}
    pts = [(0.1, 12.5, 1.183, 1602.0, 52.3)] + [(s["u"], s["Vb"], s["rho"], s["rpm"], s["T_g"]) for s in steady if s["step_id"] in (1, 2, 3)]
    for uu, V, r, n, T in pts:
        th0 = base.theta_from_speed(uu, V, r, n)
        d = {}
        for name, kv, rm, cp in CASES[1:]:
            m = perturbed(base, kv, rm, cp)
            d[name] = m.theta_from_speed(uu, V, r, n) / th0 - 1
        sens[f"u={uu:.1f}"] = dict(theta_speed=th0, rel_change=d, theta_thrust=T / float(base.thrust_g(n, r)))
    json.dump(dict(cases=summary, steady_sensitivity=sens), open(os.path.join(MODELS, "identifiability.json"), "w"), indent=2)
    write_csv(os.path.join(PROC, "ekf_identifiability.csv"), rows)
    print(json.dumps(sens, indent=1))


if __name__ == "__main__":
    main()
