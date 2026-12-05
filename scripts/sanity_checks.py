"""
Sanity checks for the backstepping controller on the simulator's plant.

  1. Saturation off, arm absent: V(t) = 1/2 z1^T Kp z1 + 1/2 z2^T M z2 is
     non-increasing from a moderate initial condition.
  2. State equal to the reference: z1 = z2 = 0 and tau = M alpha' + C alpha + D alpha + g.
  3. 1 m surge step converges with no overshoot (nominal parameters).
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "src"))
import simplant as sp  # noqa: E402
from metrics import step_metrics  # noqa: E402
from plotmode import results_dir  # noqa: E402

bs = sp.bs
RES = results_dir(os.path.join(HERE, "..", "results"))
plt.rcParams.update({"font.size": 13})
ok = True


def report(label, cond, info=""):
    print(f"[{'PASS' if cond else 'FAIL'}] {label:58s} {info}")
    return cond


ctrl = sp.BacksteppingSim()
law = ctrl.law
eta0 = np.array([0.0, 0.0, 5.0, 0.0, 0.0, 0.0])

# ---- 1. Lyapunov decrease, saturation off ----
x0 = np.concatenate([eta0 + [1.0, -0.8, 0.6, 0.25, -0.2, 0.6], [0.2, -0.1, 0.1, 0.05, -0.05, 0.1]])
ref = sp.step_ref(eta0)
r = sp.simulate(ctrl, ref, x0, 25.0, saturate=False)
V = np.array([law.lyapunov(x[:6], x[6:], ed, edd) for x, ed, edd in zip(r["x"], r["eta_d"], r["eta_d_dot"])])
Vdot_th = np.array([law.lyapunov_dot(x[:6], x[6:], ed, edd) for x, ed, edd in zip(r["x"], r["eta_d"], r["eta_d_dot"])])
dV = np.diff(V)
rel_increase = max(0.0, (dV / V[:-1]).max())
ok &= report("V(t) non-increasing (saturation off)", rel_increase < 1e-3,
             f"V0={V[0]:.3f}, V(25s)={V[-1]:.2e}, max rel. step increase={rel_increase:.1e}")
Vdot_num = np.gradient(V, r["t"])
fig, ax = plt.subplots(1, 2, figsize=(12, 4.2))
ax[0].semilogy(r["t"], V, lw=2, label="V(t)")
ax[0].set_xlabel("t [s]"); ax[0].set_ylabel("V [J]"); ax[0].set_title("Lyapunov function, backstepping (nominal)")
ax[0].grid(alpha=0.3, which="both"); ax[0].legend()
ax[1].plot(r["t"], Vdot_num, lw=2, label="numeric dV/dt")
ax[1].plot(r["t"], Vdot_th, "--", lw=2, label=r"formula $-z_1^TK_p\Lambda z_1 - z_2^T(K_d+D)z_2$")
ax[1].set_xlim(0, 10); ax[1].set_xlabel("t [s]"); ax[1].set_ylabel(r"$\dot V$ [W]")
ax[1].set_title(r"$\dot V$: numeric vs theory"); ax[1].grid(alpha=0.3); ax[1].legend(fontsize=10)
fig.tight_layout()
for ext in ("png", "pdf"):
    fig.savefig(os.path.join(RES, f"fig6_lyapunov.{ext}"), dpi=150)
plt.close(fig)
mid = (r["t"] > 0.1) & (r["t"] < 10)
gap = np.abs(Vdot_num[mid] - Vdot_th[mid]).max() / np.abs(Vdot_th[mid]).max()
print(f"       max |Vdot_numeric - Vdot_formula| / max|Vdot| (0.1-10 s, ZOH at 150 Hz) = {gap:.2e}")

# ---- 2. state on the reference -> pure feed-forward ----
href = sp.helix_ref()
e2 = ez = 0.0
for t in np.linspace(0, 60, 25):
    ed, edd, eddd = href(t)
    nu_d, _ = bs.ned_to_body_reference(ed, edd, eddd)
    z1, z2, alpha = law.errors(ed, nu_d, ed, edd)
    ez = max(ez, np.abs(z1).max(), np.abs(z2).max())
    Jm = bs.J(ed)
    alpha_dot = bs.J_inv_dot(ed, nu_d) @ edd + bs.J_inv(ed) @ eddd
    m = law.model
    ff = m.M @ alpha_dot + m.C(nu_d) @ alpha + m.D(nu_d) @ alpha + m.g(ed)
    e2 = max(e2, np.abs(law.tau(ed, nu_d, ed, edd, eddd) - ff).max())
ok &= report("on reference: z1 = z2 = 0", ez < 1e-12, f"max|z| = {ez:.1e}")
ok &= report("on reference: tau = M a' + C a + D a + g", e2 < 1e-9, f"max err = {e2:.1e}")

# reference conversion round trip (sim passes body-frame nu_d, nu_d_dot)
e3 = 0.0
for t in np.linspace(0, 60, 25):
    ed, edd, eddd = href(t)
    nu_d, nu_dd = bs.ned_to_body_reference(ed, edd, eddd)
    a, b = bs.body_to_ned_reference(ed, nu_d, nu_dd)
    e3 = max(e3, np.abs(a - edd).max(), np.abs(b - eddd).max())
ok &= report("body <-> NED reference conversion round trip", e3 < 1e-12, f"max err = {e3:.1e}")

# ---- 3. 1 m surge step, nominal, no overshoot ----
x0 = np.concatenate([eta0, np.zeros(6)])
r = sp.simulate(ctrl, sp.step_ref(eta0 + [1, 0, 0, 0, 0, 0]), x0, 30.0)
m = step_metrics(r["t"], r["x"][:, 0], 1.0, 0.0)
ok &= report("1 m surge step: no overshoot, converges", m["overshoot_pct"] < 0.5 and abs(m["ss_error"]) < 0.02,
             f"OS={m['overshoot_pct']:.2f} %, tr={m['rise_time']:.2f} s, ts={m['settling_time']:.2f} s, "
             f"ess={m['ss_error']:.1e} m")

print("\nALL SANITY CHECKS PASSED" if ok else "\nSOME SANITY CHECKS FAILED")
sys.exit(0 if ok else 1)
