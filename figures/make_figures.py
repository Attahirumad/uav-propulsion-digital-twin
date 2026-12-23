"""Regenerates every data figure of the final report from data/ and models/.

    python src/analysis/sysid_validation.py
    python src/analysis/ekf_identifiability.py
    python src/analysis/latency.py logs
    (matlab_timing.m and 'latency.py loopback' are optional, their outputs are in data/processed)
    python figures/make_figures.py            -> figures/out/*.pdf

Colours: Okabe-Ito (colour-blind safe); every series also has its own marker or line style.
"""
import csv
import datetime as dt
import json
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src", "analysis"))
from twinlib import MODELS, PROC, RAW, RUNS, check_windows, read_csv  # noqa: E402

OUT = os.path.join(HERE, "out")
os.makedirs(OUT, exist_ok=True)
BLUE, ORANGE, VERM, GREEN, SKY, PURPLE, GREY = "#0072B2", "#E69F00", "#D55E00", "#009E73", "#56B4E9", "#CC79A7", "#7a7a7a"
plt.rcParams.update({"font.family": "serif", "font.size": 8.5, "axes.titlesize": 9, "axes.labelsize": 8.5,
                     "legend.fontsize": 7.5, "xtick.labelsize": 7.5, "ytick.labelsize": 7.5, "axes.grid": True,
                     "grid.color": "#e3e3e3", "grid.linewidth": 0.6, "axes.edgecolor": "#555", "axes.axisbelow": True,
                     "lines.linewidth": 1.4, "savefig.dpi": 300, "savefig.bbox": "tight", "pdf.fonttype": 42})


def rows(path):
    out = []
    for r in csv.DictReader(open(path)):
        d = {}
        for k, v in r.items():
            try:
                d[k] = float(v)
            except ValueError:
                d[k] = v
        out.append(d)
    return out


def save(fig, name):
    fig.savefig(os.path.join(OUT, name + ".pdf"))
    fig.savefig(os.path.join(OUT, name + ".png"))
    plt.close(fig)
    print("wrote", name)


# ------------------------------------------------------------ 1. held-out parity
def fig_heldout():
    P = rows(os.path.join(PROC, "heldout_predictions.csv"))
    marks = {"TRAIN": ("o", "train 20-40 % (1 Dec)"), "TEST-V": ("s", "test: other pack, 11.5 V (30 Nov)"),
             "TEST-U": ("^", "test: 50-60 % (1 Dec)"), "TEST-10": ("D", "test: 10 % checks (1-2 Dec)")}
    fig, ax = plt.subplots(1, 2, figsize=(7.0, 3.0))
    for k, (col, key, lab) in enumerate([(0, "rpm", "speed (rpm)"), (1, "T_g", "thrust (g)")]):
        a = ax[k]
        for mname, c, lab_m in (("datasheet", GREY, "datasheet + UIUC"), ("deployed", BLUE, "calibrated (deployed)")):
            for s, (mk, _) in marks.items():
                R = [r for r in P if r["model"] == mname and r["set"] == s]
                y = [r[key] for r in R]
                yh = [r["rpm_hat"] if key == "rpm" else r["T_hat_from_u"] for r in R]
                a.scatter(y, yh, marker=mk, s=22, facecolor=c if s == "TRAIN" else "white", edgecolor=c, linewidth=1.0, zorder=3)
        lim = [0, 7000] if key == "rpm" else [0, 1350]
        a.plot(lim, lim, color="#333", lw=0.8, zorder=1)
        a.set_xlim(lim); a.set_ylim(lim); a.set_aspect("equal")
        a.set_xlabel("measured " + lab); a.set_ylabel("predicted " + lab)
        a.set_title(("(a) " if k == 0 else "(b) ") + ("speed from throttle and voltage" if k == 0 else "thrust from throttle and voltage"))
    from matplotlib.lines import Line2D
    h = [Line2D([], [], marker="o", ls="", color=BLUE, label="calibrated (deployed)"),
         Line2D([], [], marker="o", ls="", color=GREY, label="datasheet + UIUC baseline")]
    h += [Line2D([], [], marker=mk, ls="", mfc="white", mec="#333", label=lab) for _, (mk, lab) in marks.items()]
    h[2].set_mfc("#333")
    fig.legend(handles=h, loc="lower center", ncol=3, frameon=False, bbox_to_anchor=(0.5, -0.13))
    fig.tight_layout()
    save(fig, "fig_heldout_parity")


# ------------------------------------------------------------ 2. system identification
def fig_sysid():
    R = json.load(open(os.path.join(MODELS, "sysid_results.json")))
    pr = R["speed_profile"]
    fig, ax = plt.subplots(1, 3, figsize=(7.0, 2.35))
    a = ax[0]
    ke = [p["ke_fac"] for p in pr]
    a.plot(ke, [p["rpm_rmse"] for p in pr], "-o", color=BLUE, ms=3.5)
    a.axvline(0.8, color=VERM, ls="--", lw=1); a.text(0.805, 180, "deployed\n(bound)", color=VERM, fontsize=7, va="top")
    a.axvline(1.0, color=GREY, ls=":", lw=1); a.text(1.01, 120, "datasheet\nKv", color=GREY, fontsize=7, va="top")
    a.set_xlabel(r"back-EMF factor $k_{e}/k_{e,\mathrm{DS}}$"); a.set_ylabel("best speed RMSE (rpm)")
    a.set_title("(a) speed fit: profile over $k_e$")
    a = ax[1]
    a.plot(ke, [p["cp_scale"] for p in pr], "-s", color=ORANGE, ms=3.5, label="$C_P$ scale")
    a.plot(ke, [p["cp_slope"] for p in pr], "-^", color=GREEN, ms=3.5, label="$C_P$ slope (/krpm)")
    a.axvline(0.8, color=VERM, ls="--", lw=1)
    a.set_xlabel(r"$k_{e}/k_{e,\mathrm{DS}}$ (held fixed)"); a.set_ylabel("best-fit value"); a.legend(frameon=False, loc="lower left")
    a.set_title("(b) compensating $C_P$ correction")
    a = ax[2]
    P = rows(os.path.join(PROC, "steps_train_1Dec_20-40pct.csv"))
    from twinlib import Model
    base = Model()
    r = np.array([p["rpm"] for p in P]); y = np.array([p["T_g"] for p in P]) / base.thrust_g(r, np.array([p["rho"] for p in P]))
    a.scatter(r, y, s=16, color=BLUE, zorder=3, label="measured / UIUC")
    ct = R["ct"]; rr = np.linspace(2500, 5000, 50); s = (rr - 5000) / 1000
    A = np.c_[np.ones_like(s), s]
    se = np.array(ct["se"]); cov = np.array([[se[0] ** 2, ct["corr"] * se[0] * se[1]], [ct["corr"] * se[0] * se[1], se[1] ** 2]])
    m = ct["scale"] + ct["slope"] * s; sd = np.sqrt(np.einsum("ij,jk,ik->i", A, cov, A))
    from scipy.stats import t as st
    q = st.ppf(0.975, ct["dof"])
    a.fill_between(rr, m - q * sd, m + q * sd, color=SKY, alpha=0.45, lw=0, label="95 % CI of mean")
    a.plot(rr, m, color=BLUE)
    a.set_xlabel("speed (rpm)"); a.set_ylabel(r"$C_T$ correction factor"); a.legend(frameon=False, loc="lower left")
    a.set_title("(c) thrust correction, 95 % CI")
    fig.tight_layout()
    save(fig, "fig_sysid")


# ------------------------------------------------------------ 3. theta on healthy / damaged
def fig_theta():
    T = rows(os.path.join(PROC, "theta_estimates.csv"))
    fig, ax = plt.subplots(1, 2, figsize=(7.0, 2.6), gridspec_kw={"width_ratios": [1.35, 1]})
    a = ax[0]
    H = [t for t in T if not t["set"].startswith("CHECK")]
    x = np.arange(len(H))
    a.axhspan(0.92, 1.08, color="#eaf3ea", lw=0)
    a.plot(x, [t["theta_thrust"] for t in H], "o", color=BLUE, ms=4.5, label=r"thrust-based $\theta_T$ (load cell)")
    a.plot(x, [t["theta_speed"] for t in H], "x", color=VERM, ms=5, mew=1.3, label=r"speed-based $\theta$ (torque balance)")
    a.axhline(1, color="#333", lw=0.8)
    lab = []
    for t in H:
        lab.append(f"{int(round(100 * t['u']))}")
    a.set_xticks(x); a.set_xticklabels(lab)
    for s0, s1, name in ((0, 8, "train"), (9, 10, "test V"), (11, 16, "test U")):
        a.annotate("", (s0 - 0.3, 0.33), (s1 + 0.3, 0.33), arrowprops=dict(arrowstyle="-", color="#777"))
        a.text((s0 + s1) / 2, 0.35, name, ha="center", fontsize=7, color="#444")
    a.set_xlabel("throttle (%) of each healthy steady step"); a.set_ylabel(r"estimated health $\theta$")
    a.set_ylim(0.3, 1.38); a.legend(frameon=False, loc="upper center", ncol=2, fontsize=6.8)
    a.set_title("(a) healthy propeller, deployed model")
    a = ax[1]
    C = [t for t in T if t["set"].startswith("CHECK") and t["set"] != "CHECK-10 21:26"]
    for lab_, c, mk in (("healthy", BLUE, "o"), ("damaged", VERM, "s")):
        v = [t["theta_twin"] for t in C if t["label"] == lab_]
        a.scatter(np.full(len(v), 0 if lab_ == "healthy" else 1) + np.linspace(-0.12, 0.12, len(v)), v, marker=mk, s=28,
                  facecolor=c, edgecolor="white", lw=0.6, zorder=3, label=f"{lab_} (n={len(v)})")
        mu, sd = np.mean(v), np.std(v, ddof=1)
        from scipy.stats import t as st
        h = st.ppf(0.975, len(v) - 1) * sd / np.sqrt(len(v))
        a.errorbar(0.3 if lab_ == "healthy" else 1.3, mu, yerr=h, fmt="_", color="#333", capsize=3, ms=10)
    a.axhspan(1 - 0.08, 1 + 0.08, color="#eaf3ea", lw=0)
    a.axhline(1.15, color=VERM, ls="--", lw=0.9); a.text(1.55, 1.155, "ANOMALY", color=VERM, fontsize=6.5, ha="right", va="bottom")
    a.axhline(1.08, color=ORANGE, ls=":", lw=0.9); a.text(1.55, 1.085, "WARNING", color="#9a6a00", fontsize=6.5, ha="right", va="bottom")
    a.set_xticks([0, 1]); a.set_xticklabels(["healthy prop", "taped prop"]); a.set_xlim(-0.5, 1.6)
    a.set_ylabel(r"twin $\theta_T$ (vs learned healthy)"); a.legend(frameon=False, loc="upper left", fontsize=7)
    a.set_title("(b) labelled 10 % blind checks")
    fig.tight_layout()
    save(fig, "fig_theta")


# ------------------------------------------------------------ 4. identifiability (EKF with wrong parameters)
def fig_ident():
    E = rows(os.path.join(PROC, "ekf_identifiability.csv"))
    J = json.load(open(os.path.join(MODELS, "identifiability.json")))
    fig, ax = plt.subplots(1, 2, figsize=(7.0, 2.6), gridspec_kw={"width_ratios": [1.6, 1]})
    a = ax[0]
    sty = {"calibrated": (BLUE, "-"), "Kv +5 %": (ORANGE, "-"), "Kv -5 %": (ORANGE, "--"), "R_m +20 %": (GREEN, "-"),
           "R_m -20 %": (GREEN, "--"), "CP +10 %": (PURPLE, "-"), "CP -10 %": (PURPLE, "--")}
    for c, (col, ls) in sty.items():
        R = [e for e in E if e["case"] == c and np.isfinite(e["theta_ekf"])]
        a.plot([e["t"] for e in R], [e["theta_ekf"] for e in R], color=col, ls=ls, lw=1.1 if c != "calibrated" else 1.6,
               label=c.replace("R_m", "$R_m$").replace("CP", "$C_P$"))
    a.axhline(1, color="#333", lw=0.8)
    a.set_xlabel("time in 1 Dec sweep (s)"); a.set_ylabel(r"EKF $\hat\theta$ (healthy prop)")
    a.set_ylim(0.3, 1.95); a.legend(frameon=False, ncol=4, fontsize=6.3, loc="upper left")
    a.set_title("(a) speed-only EKF with deliberately wrong parameters")
    a = ax[1]
    S = J["steady_sensitivity"]["u=0.3"]["rel_change"]
    names = list(S.keys())
    y = np.arange(len(names))
    a.barh(y, [100 * S[n] for n in names], height=0.55, color=VERM)
    a.set_yticks(y); a.set_yticklabels([n.replace("R_m", "$R_m$").replace("CP", "$C_P$") for n in names]); a.invert_yaxis()
    a.axvline(0, color="#333", lw=0.8)
    a.set_xlabel(r"change in speed-based $\theta$ at 30 % (%)")
    a.set_title(r"(b) steady sensitivity ($\theta_T$: 0 % in all)")
    fig.tight_layout()
    save(fig, "fig_identifiability")


# ------------------------------------------------------------ 5. thrust-hold time series, healthy vs taped
def fig_thrusthold():
    L = read_csv(os.path.join(RUNS, "20261201_214537_thrusthold.csv"))
    t = L["wall_s"]
    fig, ax = plt.subplots(1, 2, figsize=(7.0, 2.5), sharey=False)
    for c in check_windows("20261201_214537_thrusthold.csv"):
        tm = dt.datetime.fromtimestamp(c["t_start"]).strftime("%H:%M")
        if tm not in ("21:53", "21:55"):
            continue
        m = (t >= c["t_start"] - 1) & (t <= c["t_start"] + 14)
        tt = t[m] - c["t_start"]
        col = BLUE if tm == "21:53" else VERM
        lab = "healthy prop (21:53)" if tm == "21:53" else "taped prop (21:55)"
        ax[0].plot(tt, L["T_g"][m], color=col, lw=0.9, label=lab)
        ax[0].plot(tt, L["T_target"][m], color=col, lw=0.8, ls=":")
        ax[1].plot(tt, L["rpm"][m], color=col, lw=0.9, label=lab)
    for a in ax:
        a.axvspan(1.5, 5.0, color="#f1f1f1", lw=0, zorder=0)
        a.set_xlabel("time from spin-up (s)")
    ax[0].text(3.25, 8, "assessment\nwindow", ha="center", fontsize=6.5, color="#555")
    ax[0].set_ylabel("load-cell thrust (g)"); ax[0].set_title("(a) thrust (dotted: healthy target)")
    ax[1].set_ylabel("speed (rpm)"); ax[1].set_title("(b) speed")
    ax[0].legend(frameon=False, loc="lower right")
    fig.tight_layout()
    save(fig, "fig_thrusthold")


# ------------------------------------------------------------ 6. expo field use
def fig_expo():
    C = check_windows("20261202_113804_thrusthold.csv")
    fig, ax = plt.subplots(figsize=(3.4, 2.5))
    for c in C:
        tm = dt.datetime.fromtimestamp(c["t_start"]).strftime("%H:%M")
        relearn = c["t_start"] >= [x["t_start"] for x in C if x["mode"] == "LEARN"][0]
        col = {"HEALTHY": BLUE, "WARNING": ORANGE, "ANOMALY": VERM}[c["status"]]
        mk = "*" if c["mode"] == "LEARN" else ("o" if relearn else "s")
        ax.scatter(c["rpm"], c["T_g"], marker=mk, s=60 if mk == "*" else 26, color=col, edgecolor="white", lw=0.5, zorder=3)
        ax.annotate(tm, (c["rpm"], c["T_g"]), xytext=(-22 if tm == "12:47" else (-6 if tm == "11:56" else 3), 4 if tm == "11:56" else (-7 if tm == "12:47" else 2)), textcoords="offset points", fontsize=5.5, color="#555")
    from matplotlib.lines import Line2D
    h = [Line2D([], [], marker="o", ls="", color=BLUE, label="HEALTHY"), Line2D([], [], marker="o", ls="", color=ORANGE, label="WARNING"),
         Line2D([], [], marker="o", ls="", color=VERM, label="ANOMALY"), Line2D([], [], marker="*", ls="", color=BLUE, ms=9, label="re-learn 11:56"),
         Line2D([], [], marker="s", ls="", mfc="white", mec="#333", label="before re-learn")]
    ax.legend(handles=h, frameon=False, fontsize=6.3, loc="upper right")
    ax.set_xlabel("speed at 10 % (rpm)"); ax.set_ylabel("thrust at 10 % (g)")
    ax.set_title("Expo checks, 2 Dec (twin's own verdict)")
    fig.tight_layout()
    save(fig, "fig_expo")


# ------------------------------------------------------------ 7. timing and latency
def fig_timing():
    M = rows(os.path.join(PROC, "matlab_timing.csv"))
    Lj = json.load(open(os.path.join(MODELS, "latency.json")))
    fig, ax = plt.subplots(1, 2, figsize=(7.0, 2.5), gridspec_kw={"width_ratios": [1.2, 1]})
    a = ax[0]
    keep = ["GP predict thrust_g", "Physics steady solve (fzero)", "EKF step (MotorEKF)", "TwinCore step (EKF+GP+logic)", "Simulink run, 1.5 s (fast restart)"]
    lab = ["GP query (1 output)", "steady physics (fzero)", "EKF step", "full twin step", "Simulink run (1.5 s)"]
    D = {m["step"]: m for m in M}
    y = np.arange(len(keep))
    a.barh(y, [D[k]["median_ms"] for k in keep], color=BLUE, height=0.55, label="median")
    a.scatter([D[k]["p95_ms"] for k in keep], y, marker="|", s=120, color=VERM, lw=1.8, zorder=3, label="95th pct")
    a.axvline(50, color="#333", ls="--", lw=0.9); a.text(55, -0.45, "20 Hz budget", fontsize=6.5)
    a.set_xscale("log"); a.set_yticks(y); a.set_yticklabels(lab)
    for yy, k in zip(y, keep):
        a.text(D[k]["p95_ms"] * 1.35 if D[k]["median_ms"] < 10 else 0.07, yy, f"{D[k]['median_ms']:.2f} ms" if D[k]["median_ms"] < 10 else f"{D[k]['median_ms']:.0f} ms", va="center", fontsize=6.5, color="#222" if D[k]["median_ms"] < 10 else "white")
    a.set_xlim(0.05, 5000); a.set_ylim(4.6, -0.8)
    a.set_xlabel("MATLAB R2025b time per call (ms), log scale"); a.legend(frameon=False, fontsize=6.5, loc="center right")
    a.set_title("(a) twin computation, this laptop")
    a = ax[1]
    for f, col, lab in (("20261201_110827_sweep", BLUE, "1 Dec sweep (n=3261)"), ("20261130_222521_live_thrustcheck", ORANGE, "30 Nov live (n=854)")):
        x = np.array([r["excess_ms"] for r in rows(os.path.join(PROC, f"latency_excess_{f}.csv"))])
        a.hist(x, bins=np.arange(0, 240, 6), histtype="step", lw=1.3, color=col, density=True, label=lab)
    lb = np.array([r["rtt_ms"] for r in rows(os.path.join(PROC, "latency_loopback.csv"))])
    a.hist(lb, bins=np.arange(0, 240, 6), histtype="stepfilled", color=GREY, alpha=0.5, density=True, label="laptop loopback RTT")
    a.set_yscale("log"); a.set_xlabel("delay above fastest message (ms)"); a.set_ylabel("density")
    a.legend(frameon=False, fontsize=6.5); a.set_title("(b) Wi-Fi/MQTT delay, ESP32 to twin")
    fig.tight_layout()
    save(fig, "fig_timing")


# ------------------------------------------------------------ 8. surrogate parity with GP 2-sigma
def fig_surrogate():
    R = rows(os.path.join(RAW, "doe", "surrogate_validation_predictions.csv"))
    outs = [("rpm", "speed (rpm)"), ("thrust_g", "thrust (g)"), ("i_motor_A", "current (A)"), ("t63_s", "time constant $t_{63}$ (s)")]
    fig, ax = plt.subplots(1, 4, figsize=(7.0, 2.0))
    for a, (o, lab) in zip(ax, outs):
        y = np.array([r[o + "_sim"] for r in R]); p = np.array([r[o + "_gpr"] for r in R]); s = np.array([r[o + "_sd"] for r in R])
        a.errorbar(y, p, yerr=2 * s, fmt="o", ms=2.8, color=BLUE, ecolor=SKY, elinewidth=0.8, capsize=0)
        lo, hi = min(y.min(), p.min()), max(y.max(), p.max())
        a.plot([lo, hi], [lo, hi], color="#333", lw=0.7)
        r2 = 1 - np.sum((p - y) ** 2) / np.sum((y - y.mean()) ** 2)
        a.set_title(lab, fontsize=8); a.text(0.04, 0.9, f"$R^2$={r2:.5f}", transform=a.transAxes, fontsize=6.5)
        a.set_xlabel("Simulink", fontsize=7)
    ax[0].set_ylabel("GP mean $\\pm 2\\sigma$", fontsize=7)
    fig.tight_layout()
    save(fig, "fig_surrogate")


if __name__ == "__main__":
    for f in (fig_heldout, fig_sysid, fig_theta, fig_ident, fig_thrusthold, fig_expo, fig_timing, fig_surrogate):
        f()
