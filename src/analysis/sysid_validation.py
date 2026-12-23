"""System identification of the propeller and motor corrections, with confidence
intervals, and validation on held-out measured runs (answers interim feedback 1-3).

    python src/analysis/sysid_validation.py

Training set (the only data any parameter is fitted to):
    TRAIN  1 Dec 11:08 sweep, 20/30/40 % throttle x 3 repeats, 12.4 V pack
Held-out test sets (never used for fitting):
    TEST-V   30 Nov 22:25, 10 and 20 %, a different pack state (11.5 V): the "other pack voltage"
    TEST-U   1 Dec 11:08 sweep, 50 and 60 % (outside the training throttle range; stand resonance)
    TEST-10  labelled healthy-propeller checks at 10 % (1-2 Dec), thrust-hold twin logs
Outputs: models/sysid_results.json, data/processed/*.csv
"""
import json
import os
import sys

import numpy as np
from scipy.optimize import least_squares
from scipy.stats import t as student_t

sys.path.insert(0, os.path.dirname(__file__))
from twinlib import (MODELS, PROC, Model, check_windows, deployed_model, load_log, metrics,  # noqa: E402
                     steady_steps, write_csv)

RNG = np.random.default_rng(541)
RHO_10 = 1.183   # thrust-hold logs carry no density: mean BMP280 value of the 1 Dec sweep (1.181-1.183)

# Labelled 10 % checks (runbook 1-2 Dec, team log). (file, local start time hh:mm, label)
LABELLED = [("20261201_212622_thrusthold.csv", "21:26", "healthy"),     # learning run (healthy reference)
            ("20261201_214537_thrusthold.csv", "21:45", "damaged"),
            ("20261201_214537_thrusthold.csv", "21:52", "healthy"),
            ("20261201_214537_thrusthold.csv", "21:53", "healthy"),
            ("20261201_214537_thrusthold.csv", "21:55", "damaged"),
            ("20261201_214537_thrusthold.csv", "21:57", "damaged"),
            ("20261201_214537_thrusthold.csv", "23:10", "healthy"),     # first run on the ESP32-S3
            ("20261202_081259_thrusthold.csv", "08:13", "healthy"),
            ("20261202_081259_thrusthold.csv", "08:16", "damaged")]


def hhmm(ts):
    import datetime as dt
    return dt.datetime.fromtimestamp(ts).strftime("%H:%M")


def labelled_checks():
    rows = []
    cache = {}
    for f, tm, lab in LABELLED:
        if f not in cache:
            cache[f] = check_windows(f)
        hit = [c for c in cache[f] if hhmm(c["t_start"]) == tm]
        assert hit, (f, tm)
        c = dict(hit[0]); c["label"] = lab; c["time"] = tm; c["rho"] = RHO_10
        rows.append(c)
    return rows


def main():
    os.makedirs(PROC, exist_ok=True)
    sweep = load_log("20261201_110827_sweep.csv")
    train = steady_steps(sweep, u_targets={0.2, 0.3, 0.4})
    test_u = steady_steps(sweep, u_targets={0.5, 0.6})
    test_v = steady_steps(load_log("20261130_222521_live_thrustcheck.csv", sign=-1.0))
    checks = labelled_checks()
    test_10 = [c for c in checks if c["label"] == "healthy"]
    for name, rows in (("steps_train_1Dec_20-40pct", train), ("steps_testU_1Dec_50-60pct", test_u),
                       ("steps_testV_30Nov_11V", test_v), ("checks_10pct_labelled", checks)):
        write_csv(os.path.join(PROC, name + ".csv"), rows)

    R = {}
    # ---------------------------------------------------- 1. thrust: CT scale + slope (linear least squares)
    base = Model()
    def ct_rows(rows):
        rpm = np.array([r["rpm"] for r in rows]); T = np.array([r["T_g"] for r in rows]); rho = np.array([r["rho"] for r in rows])
        y = T / base.thrust_g(rpm, rho)                      # measured CT / UIUC CT
        A = np.c_[np.ones_like(rpm), (rpm - 5000) / 1000]
        return A, y
    A, y = ct_rows(train)
    beta, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ beta; dof = len(y) - 2; s2 = res @ res / dof
    cov = s2 * np.linalg.inv(A.T @ A); se = np.sqrt(np.diag(cov)); tq = student_t.ppf(0.975, dof)
    boot = []
    reps = np.array([1, 1, 1, 2, 2, 2, 3, 3, 3])              # step order 20,30,40 | 40,30,20 | 20,30,40
    for _ in range(4000):                                     # bootstrap over whole repeats (they share drift)
        pick = RNG.integers(1, 4, 3)
        idx = np.concatenate([np.flatnonzero(reps == p) for p in pick])
        if len(np.unique(A[idx, 1].round(3))) < 2:
            continue
        boot.append(np.linalg.lstsq(A[idx], y[idx], rcond=None)[0])
    boot = np.array(boot)
    R["ct"] = dict(scale=beta[0], slope=beta[1], se=se.tolist(), ci95=[[beta[i] - tq * se[i], beta[i] + tq * se[i]] for i in range(2)],
                   corr=float(cov[0, 1] / se[0] / se[1]), dof=dof, resid_sd=float(np.sqrt(s2)),
                   boot_ci95=np.percentile(boot, [2.5, 97.5], axis=0).T.tolist(), n_boot=len(boot))

    # ---------------------------------------------------- 2. speed: [ke_fac, CP scale, CP slope] (nonlinear LS)
    def spd_model(p, ke_fixed=None):
        kef = p[0] if ke_fixed is None else ke_fixed
        cps = p[-2:]
        return Model(ke_fac=kef, cp=cps, ct=(beta[0], beta[1]))
    def resid(p, rows, ke_fixed=None):
        m = spd_model(p, ke_fixed)
        return np.array([(m.rpm(r["u"], r["Vb"], r["rho"]) - r["rpm"]) / r["rpm"] for r in rows])
    def fit(p0, ke_fixed=None, rows=train):
        sol = least_squares(resid, p0, args=(rows, ke_fixed), x_scale="jac", diff_step=1e-4)
        J = sol.jac; dof = len(rows) - len(p0); s2 = 2 * sol.cost / dof
        cov = s2 * np.linalg.pinv(J.T @ J)
        return sol, cov, dof
    sol3, cov3, dof3 = fit(np.array([0.9, 1.0, 0.0]))
    sd3 = np.sqrt(np.diag(cov3)); corr3 = cov3 / np.outer(sd3, sd3)
    JtJ = sol3.jac.T @ sol3.jac
    R["speed_3p"] = dict(p=sol3.x.tolist(), se=sd3.tolist(), corr=corr3.tolist(),
                         cond_JtJ=float(np.linalg.cond(JtJ)), dof=dof3, rmse_rel=float(np.sqrt(2 * sol3.cost / len(train))))
    # profile: for each fixed ke_fac, best CP fit -> shows the ridge (non-identifiability)
    prof = []
    for kef in np.linspace(0.75, 1.10, 15):
        s, _, _ = fit(np.array([1.0, 0.0]), ke_fixed=kef)
        prof.append(dict(ke_fac=float(kef), cp_scale=float(s.x[0]), cp_slope=float(s.x[1]),
                         rpm_rmse=float(np.sqrt(np.mean([(spd_model(s.x, kef).rpm(r["u"], r["Vb"], r["rho"]) - r["rpm"]) ** 2 for r in train])))))
    R["speed_profile"] = prof
    # datasheet Kv kept (ke_fac = 1): two identifiable parameters with CIs
    sol2, cov2, dof2 = fit(np.array([1.0, 0.0]), ke_fixed=1.0)
    sd2 = np.sqrt(np.diag(cov2)); tq2 = student_t.ppf(0.975, dof2)
    R["speed_2p_keDatasheet"] = dict(p=sol2.x.tolist(), se=sd2.tolist(), ci95=[[sol2.x[i] - tq2 * sd2[i], sol2.x[i] + tq2 * sd2[i]] for i in range(2)],
                                     corr=float(cov2[0, 1] / sd2[0] / sd2[1]), dof=dof2)

    # ---------------------------------------------------- 3. models compared on held-out data
    models = {"datasheet": Model(), "deployed": deployed_model(),
              "reid_keDS": Model(ke_fac=1.0, cp=tuple(sol2.x), ct=(beta[0], beta[1]))}
    sets = {"TRAIN": train, "TEST-V": test_v, "TEST-U": test_u, "TEST-10": test_10}
    sets["TEST-all"] = test_v + test_u + test_10
    val = {}
    pred_rows = []
    for mname, m in models.items():
        for sname, rows in sets.items():
            rpm_y = np.array([r["rpm"] for r in rows]); T_y = np.array([r["T_g"] for r in rows])
            rpm_hat = np.array([m.rpm(r["u"], r["Vb"], r["rho"]) for r in rows])
            T_at_meas = np.array([float(m.thrust_g(r["rpm"], r["rho"])) for r in rows])     # thrust branch alone
            T_full = np.array([float(m.thrust_g(ph, r["rho"])) for ph, r in zip(rpm_hat, rows)])   # throttle -> thrust
            val[f"{mname}|{sname}"] = dict(speed=metrics(rpm_y, rpm_hat), thrust_given_rpm=metrics(T_y, T_at_meas),
                                            thrust_from_throttle=metrics(T_y, T_full))
            if sname != "TEST-all":
                for r, a, b, c in zip(rows, rpm_hat, T_at_meas, T_full):
                    pred_rows.append(dict(model=mname, set=sname, u=r["u"], Vb=r["Vb"], rho=r["rho"], rpm=r["rpm"], T_g=r["T_g"],
                                          rpm_hat=a, T_hat_given_rpm=b, T_hat_from_u=c))
    R["validation"] = val
    write_csv(os.path.join(PROC, "heldout_predictions.csv"), pred_rows)

    # ---------------------------------------------------- 4. theta on the healthy propeller
    dep = models["deployed"]
    th_rows = []
    for sname, rows in (("TRAIN", train), ("TEST-V", test_v), ("TEST-U", test_u)):
        for r in rows:
            th_rows.append(dict(set=sname, label="healthy", u=r["u"], rpm=r["rpm"], Vb=r["Vb"],
                                theta_thrust=r["T_g"] / float(dep.thrust_g(r["rpm"], r["rho"])),
                                theta_speed=dep.theta_from_speed(r["u"], r["Vb"], r["rho"], r["rpm"]), theta_twin=np.nan, theta_ref=np.nan))
    ref = [c for c in checks if c["time"] == "21:26"][0]
    k_ref = ref["T_g"] / ref["rpm"] ** 2                       # the twin's learned healthy reference
    for c in checks:
        th_rows.append(dict(set="CHECK-10 " + c["time"], label=c["label"], u=c["u"], rpm=c["rpm"], Vb=c["Vb"],
                            theta_thrust=c["T_g"] / float(dep.thrust_g(c["rpm"], RHO_10)),
                            theta_speed=dep.theta_from_speed(c["u"], c["Vb"], RHO_10, c["rpm"]),
                            theta_twin=c["theta_twin"], theta_ref=(c["T_g"] / c["rpm"] ** 2) / k_ref))
    write_csv(os.path.join(PROC, "theta_estimates.csv"), th_rows)
    def summ(v):
        v = np.asarray(v, float); v = v[np.isfinite(v)]
        tq = student_t.ppf(0.975, len(v) - 1)
        return dict(n=len(v), mean=float(v.mean()), sd=float(v.std(ddof=1)), ci95=[float(v.mean() - tq * v.std(ddof=1) / np.sqrt(len(v))), float(v.mean() + tq * v.std(ddof=1) / np.sqrt(len(v)))],
                    min=float(v.min()), max=float(v.max()))
    H = [r for r in th_rows if r["label"] == "healthy"]
    Hc = [r for r in th_rows if r["label"] == "healthy" and r["set"].startswith("CHECK")]
    Dc = [r for r in th_rows if r["label"] == "damaged"]
    R["theta"] = dict(thrust_all_healthy=summ([r["theta_thrust"] for r in H]),
                      speed_all_healthy=summ([r["theta_speed"] for r in H]),
                      twin_healthy_checks=summ([r["theta_twin"] for r in Hc if r["set"] != "CHECK-10 21:26"]),
                      twin_damaged_checks=summ([r["theta_twin"] for r in Dc]),
                      ref_healthy_checks=summ([r["theta_ref"] for r in Hc if r["set"] != "CHECK-10 21:26"]),
                      ref_damaged_checks=summ([r["theta_ref"] for r in Dc]))
    json.dump(R, open(os.path.join(MODELS, "sysid_results.json"), "w"), indent=2, default=float)
    print(json.dumps({k: R[k] for k in ("ct", "speed_3p", "speed_2p_keDatasheet", "theta")}, indent=1, default=float))
    for k, v in val.items():
        print(f"{k:28s} speed RMSE {v['speed']['RMSE']:7.1f} max {v['speed']['maxabs']:6.1f} | T|rpm RMSE {v['thrust_given_rpm']['RMSE']:6.1f} max {v['thrust_given_rpm']['maxabs']:6.1f} NRMSE {v['thrust_given_rpm']['NRMSE']:5.1f}| T|u RMSE {v['thrust_from_throttle']['RMSE']:6.1f}")


if __name__ == "__main__":
    main()
