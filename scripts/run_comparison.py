"""
Regenerate every figure and table of the PD vs backstepping comparison.

    python3 scripts/run_comparison.py

Same plant, same 150 Hz zero-order hold, same thruster allocation and saturation, same initial conditions for all controllers:
    BS       : backstepping, wn = 1 rad/s on every DOF (docs/controller.md Sec. 2.6)
    PD       : the simulator's PID exactly as provided (Ki = 0 -> PD + gravity comp.)
    PD-BW    : the same PD law re-tuned ONLY so its S1 rise time is within
               +-10 % of the backstepping rise time (per DOF, one scale factor c:
               Kp -> c^2 Kp, Kd -> c Kd, found by bisection)

Outputs go to results/: metrics_table.csv/.md, gains_table.md and fig1..fig6 (PNG 150 dpi + PDF).
"""
import csv
import os
import subprocess
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
import simplant as sp  # noqa: E402
from metrics import _trapz, error_metrics, step_metrics  # noqa: E402
from plotmode import NO_TITLES, results_dir  # noqa: E402

bs = sp.bs
RES_TABLES = os.path.join(HERE, "..", "results")
RES = results_dir(RES_TABLES)          # figures (results/no_titles/ when NO_TITLES=1)
plt.rcParams.update({"font.size": 13, "axes.titlesize": 14, "legend.fontsize": 11})

DOF = ["x", "y", "z", "roll", "pitch", "yaw"]
UNIT = ["m", "m", "m", "deg", "deg", "deg"]
ANG = np.array([0, 0, 0, 1, 1, 1], bool)
D2R = np.pi / 180
ETA0 = np.array([0.0, 0.0, 5.0, 0.0, 0.0, 0.0])      # start 5 m deep (below the buoyancy ramp)
X0 = np.concatenate([ETA0, np.zeros(6)])
STEP = np.array([1.0, 1.0, 1.0, 15 * D2R, 15 * D2R, 45 * D2R])
T_STEP = 40.0
COLORS = {"BS": "tab:blue", "PD": "tab:red", "PD-BW": "tab:orange"}
LABELS = {"BS": "Backstepping", "PD": "PD (as provided)", "PD-BW": "PD (bandwidth-matched)"}


def to_units(e):
    """Convert columns that are angles to degrees."""
    e = np.array(e, float)
    e[..., ANG] /= D2R
    return e


def savefig(fig, name):
    fig.tight_layout()
    for ext in ("png", "pdf"):
        fig.savefig(os.path.join(RES, f"{name}.{ext}"), dpi=150)
    plt.close(fig)


def effort(r):
    """Thruster energy int sum(u^2) dt [N^2 s], peak thruster force, saturation fraction."""
    u = r["u"]
    return {"energy": _trapz((u**2).sum(1), r["t"]),
            "peak_thrust": float(np.abs(u).max()),
            "sat_fraction": float(r["sat"].mean()),
            # thrust jitter: RMS sample-to-sample change of the thruster forces [N]
            "thrust_jitter": float(np.sqrt(np.mean(np.diff(u, axis=0) ** 2)))}


def step_run(ctrl, i, p_plant=None, T=T_STEP):
    target = ETA0.copy(); target[i] += STEP[i]
    return sp.simulate(ctrl, sp.step_ref(target), X0, T, p_plant=p_plant)


def step_row(r, i, y0, yf):
    y = r["x"][:, i]
    if np.isnan(y).any():
        return {"overshoot_pct": np.nan, "rise_time": np.nan, "settling_time": np.nan, "ss_error": np.nan}
    m = step_metrics(r["t"], y, yf, y0)
    if ANG[i]:
        m["ss_error"] /= D2R
    return m


rows = []


def add(scen, ctrl, dof, **kw):
    row = {"scenario": scen, "controller": LABELS[ctrl], "dof": dof}
    row.update({k: (float(v) if v is not None else np.nan) for k, v in kw.items()})
    rows.append(row)


# =============================================================================
# 0. sanity checks gate the comparison
# =============================================================================
print("== sanity checks ==")
for s in ("check_plant.py", "sanity_checks.py"):
    if subprocess.call([sys.executable, os.path.join(HERE, s)]) != 0:
        sys.exit(f"{s} failed: comparison not run")

# =============================================================================
# 1. controllers and the bandwidth-matched PD
# =============================================================================
BS = sp.BacksteppingSim()
PD = sp.PIDSim()
bs_rise = np.array([step_row(step_run(BS, i), i, ETA0[i], ETA0[i] + STEP[i])["rise_time"] for i in range(6)])

print("== tuning bandwidth-matched PD (bisection on c per DOF) ==")
scale = np.ones(6)
for i in range(6):
    lo, hi = np.log(0.05), np.log(30.0)
    for _ in range(22):
        c = np.exp(0.5 * (lo + hi))
        kp, kd = sp.VP.pid_kp.copy(), sp.VP.pid_kd.copy()
        kp[i] *= c**2; kd[i] *= c
        tr = step_row(step_run(sp.PIDSim(kp, sp.VP.pid_ki, kd), i, T=30.0), i, ETA0[i], ETA0[i] + STEP[i])["rise_time"]
        if np.isnan(tr) or tr > bs_rise[i]:
            lo = np.log(c)              # too slow -> raise gains
        else:
            hi = np.log(c)
    scale[i] = np.exp(0.5 * (lo + hi))
    print(f"   {DOF[i]:5s} c = {scale[i]:.3f}  (target rise {bs_rise[i]:.2f} s, got {tr:.2f} s)")
PDBW = sp.PIDSim(sp.VP.pid_kp * scale**2, sp.VP.pid_ki, sp.VP.pid_kd * scale, name="PD-BW")
CTRLS = {"BS": BS, "PD": PD, "PD-BW": PDBW}

# gains table
law = BS.law
with open(os.path.join(RES_TABLES, "gains_table.md"), "w") as f:
    f.write("| Controller | Gain | " + " | ".join(DOF) + " |\n|---|---|" + "---|" * 6 + "\n")
    f.write("| Backstepping | wn [rad/s] | " + " | ".join(f"{v:.2f}" for v in bs.WN) + " |\n")
    for nm, M in (("Kp", law.Kp), ("Kd", law.Kd), ("Lam", law.Lam)):
        f.write(f"| Backstepping | {nm} | " + " | ".join(f"{v:.3f}" for v in np.diag(M)) + " |\n")
    for lab, c in (("PD (as provided)", PD), ("PD (bandwidth-matched)", PDBW)):
        for nm, k in (("Kp", c.kp), ("Ki", c.ki), ("Kd", c.kd)):
            f.write(f"| {lab} | {nm} | " + " | ".join(f"{v:.3f}" for v in k) + " |\n")
    f.write("\nPD-BW scale factors c (Kp*c^2, Kd*c): " + ", ".join(f"{d}={v:.3f}" for d, v in zip(DOF, scale)) + "\n")
print(open(os.path.join(RES_TABLES, "gains_table.md")).read())

# =============================================================================
# S1: individual steps
# =============================================================================
print("== S1 individual steps ==")
S1 = {k: [step_run(c, i) for i in range(6)] for k, c in CTRLS.items()}
for k in CTRLS:
    for i in range(6):
        r = S1[k][i]
        add("S1 step", k, DOF[i], **step_row(r, i, ETA0[i], ETA0[i] + STEP[i]), **effort(r))

fig, axs = plt.subplots(2, 3, figsize=(16, 8.5))
for i, ax in enumerate(axs.flat):
    for k in CTRLS:
        r = S1[k][i]
        ax.plot(r["t"], to_units(r["x"][:, :6])[:, i] - to_units(ETA0)[i], color=COLORS[k], lw=2, label=LABELS[k])
    ax.axhline(to_units(STEP)[i], color="k", ls="--", lw=1, label="reference")
    ax.set_title(f"{DOF[i]} step ({to_units(STEP)[i]:g} {UNIT[i]})")
    ax.set_xlabel("t [s]"); ax.set_ylabel(f"{DOF[i]} - {DOF[i]}(0) [{UNIT[i]}]"); ax.grid(alpha=0.3)
axs[0, 0].legend(loc="lower right")
savefig(fig, "fig1_S1_step_responses")

# effort figure: thruster forces in the surge step and the helix (S4, below)
fig, axs = plt.subplots(1, 3, figsize=(16, 4.5), sharey=True)
for ax, k in zip(axs, CTRLS):
    r = S1[k][0]
    ax.plot(r["t"], r["u"], lw=1.3)
    ax.axhline(sp.F_MAX, color="k", ls=":"); ax.axhline(sp.F_MIN, color="k", ls=":")
    ax.set_xlim(0, 15); ax.set_title(f"{LABELS[k]}: 1 m surge step")
    ax.set_xlabel("t [s]"); ax.grid(alpha=0.3)
axs[0].set_ylabel("thruster force [N]")
if NO_TITLES:                 # the controller name was only in the title
    for ax, k in zip(axs, CTRLS):
        ax.set_ylabel(f"{LABELS[k]}\nthruster force [N]")
axs[0].legend([f"T{j + 1}" for j in range(8)] + ["limits"], ncol=3, fontsize=9)
savefig(fig, "fig5_S1_thruster_forces")

# =============================================================================
# S2: combined step x = y = z = 1 m, yaw 45 deg
# =============================================================================
print("== S2 combined step ==")
target = ETA0 + np.array([1, 1, 1, 0, 0, 45 * D2R])
S2 = {k: sp.simulate(c, sp.step_ref(target), X0, T_STEP) for k, c in CTRLS.items()}
for k in CTRLS:
    eff = effort(S2[k])
    for i in (0, 1, 2, 5):
        add("S2 combined", k, DOF[i], **step_row(S2[k], i, ETA0[i], target[i]), **eff)
    for i in (3, 4):        # coupling: peak excursion of the regulated roll/pitch
        add("S2 combined", k, DOF[i] + " (peak dev.)", max_abs=np.abs(S2[k]["x"][:, i]).max() / D2R)

# =============================================================================
# S3: far initial condition
# =============================================================================
print("== S3 far initial condition ==")
x0_far = X0.copy()
x0_far[:6] += [3 / np.sqrt(3), -3 / np.sqrt(3), 3 / np.sqrt(3), 40 * D2R, -30 * D2R, 150 * D2R]
S3 = {k: sp.simulate(c, sp.step_ref(ETA0), x0_far, 60.0) for k, c in CTRLS.items()}
fig, axs = plt.subplots(1, 2, figsize=(14, 4.8))
for k in CTRLS:
    r = S3[k]
    e = r["x"][:, :6] - r["eta_d"]
    ep, ea = np.linalg.norm(e[:, :3], axis=1), np.linalg.norm(e[:, 3:], axis=1) / D2R
    conv = bool(np.isfinite(ep[-1]) and ep[-1] < 0.05 and ea[-1] < 2.0)
    out = np.nonzero(ep > 0.02 * ep[0])[0]
    ts = r["t"][out[-1] + 1] if out.size and out[-1] < len(ep) - 1 else np.nan
    eff = effort(r)
    add("S3 far IC", k, "position", converged=conv, max_abs=np.nanmax(ep), settling_time=ts,
        ss_error=ep[-1], **eff)
    add("S3 far IC", k, "attitude", converged=conv, max_abs=np.nanmax(ea), ss_error=ea[-1], **eff)
    axs[0].semilogy(r["t"], ep, color=COLORS[k], lw=2, label=LABELS[k])
    axs[1].semilogy(r["t"], ea, color=COLORS[k], lw=2, label=LABELS[k])
axs[0].set_ylabel(r"$\|p - p_d\|$ [m]"); axs[1].set_ylabel(r"$\|\Theta - \Theta_d\|$ [deg]")
axs[0].set_title("S3: position error norm"); axs[1].set_title("S3: attitude error norm")
for ax in axs:
    ax.set_xlabel("t [s]"); ax.grid(alpha=0.3, which="both"); ax.legend()
savefig(fig, "fig2_S3_far_ic_error_norm")

# =============================================================================
# S4: helix tracking  /  S5: + constant 0.2 m/s current in x
# =============================================================================
print("== S4 helix, S5 current ==")
href = sp.helix_ref()
ed0, edd0, eddd0 = href(0.0)
nu_d0, _ = bs.ned_to_body_reference(ed0, edd0, eddd0)
xh0 = np.concatenate([ed0, nu_d0])
T_HELIX = 2 * 2 * np.pi / 0.1          # two turns
S4 = {k: sp.simulate(c, href, xh0, T_HELIX) for k, c in CTRLS.items()}
p_cur = sp.plant_params(current=[0.2, 0, 0, 0, 0, 0])
S5h = {k: sp.simulate(c, href, xh0, T_HELIX, p_plant=p_cur) for k, c in CTRLS.items()}
S5s = {k: sp.simulate(c, sp.step_ref(ETA0 + [1, 0, 0, 0, 0, 0]), X0, 60.0, p_plant=p_cur) for k, c in CTRLS.items()}


def tracking_rows(scen, runs):
    for k in CTRLS:
        r = runs[k]
        e = to_units(r["x"][:, :6] - r["eta_d"])
        eff = effort(r)
        ep = np.linalg.norm(e[:, :3], axis=1)
        em = error_metrics(r["t"], ep)
        add(scen, k, "position |e|", rms=em["rms"][0], max_abs=em["max_abs"][0], iae=em["iae"][0],
            itae=em["itae"][0], **eff)
        em = error_metrics(r["t"], e)
        for i in range(6):
            add(scen, k, DOF[i], rms=em["rms"][i], max_abs=em["max_abs"][i], iae=em["iae"][i], itae=em["itae"][i])


tracking_rows("S4 helix", S4)
tracking_rows("S5 helix + current", S5h)
for k in CTRLS:
    r = S5s[k]
    e = r["x"][:, :6] - r["eta_d"]
    tail = r["t"] >= r["t"][-1] - 5
    add("S5 surge step + current", k, "x", ss_error=np.abs(e[tail, 0].mean()),
        rms=error_metrics(r["t"], e[:, 0])["rms"][0], **effort(r))
    add("S5 surge step + current", k, "position |e|", ss_error=np.linalg.norm(e[tail, :3].mean(0)))
    add("S5 surge step + current", k, "yaw", ss_error=np.abs(e[tail, 5].mean()) / D2R)

fig = plt.figure(figsize=(16, 6))
ax3 = fig.add_subplot(1, 2, 1, projection="3d")
r = S4["BS"]
ax3.plot(r["eta_d"][:, 0], r["eta_d"][:, 1], r["eta_d"][:, 2], "k--", lw=1.5, label="reference")
for k in CTRLS:
    ax3.plot(S4[k]["x"][:, 0], S4[k]["x"][:, 1], S4[k]["x"][:, 2], color=COLORS[k], lw=1.8, label=LABELS[k])
ax3.invert_zaxis()
ax3.set_xlabel("x (N) [m]"); ax3.set_ylabel("y (E) [m]"); ax3.set_zlabel("z (down) [m]")
ax3.set_title("S4 helix tracking (NED)"); ax3.legend(fontsize=10)
ax = fig.add_subplot(2, 2, 2)
for k in CTRLS:
    e = S4[k]["x"][:, :6] - S4[k]["eta_d"]
    ax.plot(S4[k]["t"], np.linalg.norm(e[:, :3], axis=1), color=COLORS[k], lw=2, label=LABELS[k])
ax.set_ylabel("|position error| [m]"); ax.grid(alpha=0.3); ax.legend(); ax.set_title("S4 tracking error")
ax = fig.add_subplot(2, 2, 4)
for k in CTRLS:
    e = S4[k]["x"][:, :6] - S4[k]["eta_d"]
    ax.plot(S4[k]["t"], np.linalg.norm(e[:, 3:], axis=1) / D2R, color=COLORS[k], lw=2, label=LABELS[k])
ax.set_ylabel("|attitude error| [deg]"); ax.set_xlabel("t [s]"); ax.grid(alpha=0.3); ax.legend(fontsize=10)
savefig(fig, "fig3_S4_helix")

fig, axs = plt.subplots(1, 2, figsize=(14, 4.5))
for k in CTRLS:
    e = S5h[k]["x"][:, :6] - S5h[k]["eta_d"]
    axs[0].plot(S5h[k]["t"], np.linalg.norm(e[:, :3], axis=1), color=COLORS[k], lw=2, label=LABELS[k])
    axs[1].plot(S5s[k]["t"], S5s[k]["x"][:, 0], color=COLORS[k], lw=2, label=LABELS[k])
axs[1].axhline(1.0, color="k", ls="--", lw=1, label="reference")
axs[0].set_title("S5 helix, 0.2 m/s current in x"); axs[0].set_ylabel("|position error| [m]")
axs[1].set_title("S5 1 m surge step, 0.2 m/s current"); axs[1].set_ylabel("x [m]")
for ax in axs:
    ax.set_xlabel("t [s]"); ax.grid(alpha=0.3); ax.legend()
savefig(fig, "fig7_S5_current")

# =============================================================================
# S6: model mismatch (plant perturbed, controllers keep nominal values)
# =============================================================================
print("== S6 model mismatch ==")
p_pert = sp.plant_params(sp.perturbed_params())
S6 = {k: [step_run(c, i, p_plant=p_pert) for i in range(6)] for k, c in CTRLS.items()}
for k in CTRLS:
    for i in range(6):
        add("S6 mismatch", k, DOF[i], **step_row(S6[k][i], i, ETA0[i], ETA0[i] + STEP[i]), **effort(S6[k][i]))

fig, axs = plt.subplots(1, 3, figsize=(17, 4.8))
w = 0.13
for j, (key, lab) in enumerate((("overshoot_pct", "overshoot [%]"), ("settling_time", "2 % settling time [s]"),
                                ("ss_error", "steady-state error [m or deg]"))):
    ax = axs[j]
    for n, k in enumerate(CTRLS):
        for s, (scen, hatch) in enumerate((("S1 step", ""), ("S6 mismatch", "//"))):
            vals = [next(r[key] for r in rows if r["scenario"] == scen and r["controller"] == LABELS[k] and r["dof"] == d)
                    for d in DOF]
            ax.bar(np.arange(6) + (2 * n + s - 2.5) * w, np.nan_to_num(vals, nan=0.0), w, color=COLORS[k],
                   hatch=hatch, edgecolor="k", lw=0.5, label=f"{LABELS[k]} ({'nominal' if s == 0 else 'mismatch'})")
    ax.set_xticks(range(6)); ax.set_xticklabels(DOF); ax.set_ylabel(lab); ax.grid(alpha=0.3, axis="y")
    if key == "ss_error":
        ax.set_yscale("symlog", linthresh=1e-3)
axs[0].legend(fontsize=8.5, ncol=1)
fig.suptitle("S6 robustness: plant added mass +30 %, damping -30 %, buoyancy +1 % (controllers nominal)")
savefig(fig, "fig4_S6_robustness")

# =============================================================================
# S7: realism:
#   * plant mismatch of S6 (added mass +30 %, damping -30 %, buoyancy +1 %)
#   * measurement noise on the state the controller sees
#   * fixed-heading helix (time-varying body-frame reference), start 0.5 m off
#   * combined step of S2 under the same noise and mismatch
# =============================================================================
print("== S7 realism (noise + mismatch) ==")
NOISE = np.r_[[0.02] * 3, [0.5 * D2R] * 3, [0.01] * 3, [0.5 * D2R] * 3]   # m, rad, m/s, rad/s (1 sigma)
href7 = sp.helix_ref(yaw_rate=0.0)
ed, edd, eddd = href7(0.0)
x07 = np.concatenate([ed + [0.3, -0.3, 0.3, 0, 0, 0], bs.ned_to_body_reference(ed, edd, eddd)[0]])
S7h = {k: sp.simulate(c, href7, x07, T_HELIX, p_plant=p_pert, noise=NOISE, seed=7) for k, c in CTRLS.items()}
S7s = {k: sp.simulate(c, sp.step_ref(target), X0, T_STEP, p_plant=p_pert, noise=NOISE, seed=7)
       for k, c in CTRLS.items()}
for k in CTRLS:
    r = S7h[k]
    e = to_units(r["x"][:, :6] - r["eta_d"])
    after = r["t"] >= 20.0                     # after the initial-offset transient
    eff = effort(r)
    for lab, en in (("position |e|", np.linalg.norm(e[:, :3], axis=1)), ("attitude |e|", np.linalg.norm(e[:, 3:], axis=1))):
        em = error_metrics(r["t"][after], en[after])
        add("S7 helix (fixed heading) + noise + mismatch", k, lab, rms=em["rms"][0], max_abs=em["max_abs"][0],
            iae=em["iae"][0], itae=em["itae"][0], **eff)
    eff = effort(S7s[k])
    for i in (0, 1, 2, 5):
        add("S7 combined step + noise + mismatch", k, DOF[i], **step_row(S7s[k], i, ETA0[i], target[i]), **eff)

fig, axs = plt.subplots(2, 2, figsize=(17, 8))
for k in CTRLS:
    r = S7h[k]
    e = r["x"][:, :6] - r["eta_d"]
    axs[0, 0].plot(r["t"], np.linalg.norm(e[:, :3], axis=1), color=COLORS[k], lw=1.5, label=LABELS[k])
    axs[1, 0].plot(r["t"], np.linalg.norm(e[:, 3:], axis=1) / D2R, color=COLORS[k], lw=1.5, label=LABELS[k])
for ax, k in zip((axs[0, 1], axs[1, 1]), ("BS", "PD")):
    r = S7h[k]
    m = (r["t"] > 40) & (r["t"] < 50)
    ax.plot(r["t"][m], r["u"][m], lw=1,
            label=[f"T{j + 1} ({'horizontal' if j < 4 else 'vertical'})" for j in range(8)])
    ax.set_title(f"{LABELS[k]}: thruster forces, 10 s window")
    ax.set_ylabel(f"{LABELS[k]}\nthruster force [N]" if NO_TITLES else "thruster force [N]")
    ax.set_xlabel("t [s]"); ax.grid(alpha=0.3)
    ax.legend(fontsize=9, ncol=1, loc="center left", bbox_to_anchor=(1.01, 0.5))
axs[0, 0].set_yscale("log"); axs[1, 0].set_yscale("log")
axs[0, 0].set_title("S7 helix (fixed heading), noise + model mismatch")
axs[0, 0].set_ylabel("|position error| [m]"); axs[1, 0].set_ylabel("|attitude error| [deg]")
axs[1, 0].set_xlabel("t [s]")
for ax in axs[:, 0]:
    ax.grid(alpha=0.3, which="both"); ax.legend(fontsize=10)
savefig(fig, "fig8_S7_realism")

# =============================================================================
# Lyapunov function with saturation ON (S3) next to the nominal check
# =============================================================================
r = S3["BS"]
V = np.array([law.lyapunov(x[:6], x[6:], ed, edd) for x, ed, edd in zip(r["x"], r["eta_d"], r["eta_d_dot"])])
fig, ax = plt.subplots(figsize=(8, 4.5))
ax.semilogy(r["t"], V, lw=2, color=COLORS["BS"], label="V(t), S3 far IC, saturation ON")
ax.set_xlabel("t [s]"); ax.set_ylabel("V [J]"); ax.grid(alpha=0.3, which="both"); ax.legend()
ax.set_title("Backstepping Lyapunov function under thruster saturation")
savefig(fig, "fig6b_lyapunov_S3_saturated")
dV = np.diff(V)
print(f"   S3 (saturated) V: V0={V[0]:.1f}, final={V[-1]:.2e}, increasing steps: {np.mean(dV > 0) * 100:.1f} %")

# =============================================================================
# tables
# =============================================================================
COLS = ["scenario", "controller", "dof", "overshoot_pct", "rise_time", "settling_time", "ss_error",
        "rms", "max_abs", "iae", "itae", "converged", "energy", "peak_thrust", "sat_fraction", "thrust_jitter"]
with open(os.path.join(RES_TABLES, "metrics_table.csv"), "w", newline="") as f:
    wr = csv.DictWriter(f, fieldnames=COLS)
    wr.writeheader()
    for r in rows:
        wr.writerow({c: r.get(c, "") for c in COLS})


def fmt(v):
    if v == "" or v is None or (isinstance(v, float) and np.isnan(v)):
        return "–"
    if isinstance(v, str):
        return v
    return f"{v:.3g}"


with open(os.path.join(RES_TABLES, "metrics_table.md"), "w") as f:
    f.write("Units: positions m, angles deg, times s, energy = int sum(thruster force^2) dt [N^2 s], "
            "peak thrust N, sat_fraction = fraction of samples with >= 1 thruster at its limit, "
            "thrust_jitter = RMS sample-to-sample change of thruster force [N].\n"
            "S1-S6 are idealized (controller model == plant, perfect state measurement); S7 adds noise and mismatch, "
            "and its helix errors are measured after t = 20 s.\n"
            "converged: 1 = yes, 0 = no. rise = 10-90 %, settling = 2 % band, ss_error = mean |error| over the last 2 s "
            "(5 s for S5).\n\n")
    f.write("| " + " | ".join(COLS) + " |\n|" + "---|" * len(COLS) + "\n")
    for r in rows:
        f.write("| " + " | ".join(fmt(r.get(c, "")) for c in COLS) + " |\n")
print(f"wrote {len(rows)} rows to results/metrics_table.csv and .md")
