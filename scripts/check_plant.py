"""
Check that the controller's nominal model matches the simulator's compiled plant.

"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))
import simplant as sp  # noqa: E402

bs = sp.bs
H = 1e-6
P = sp.plant_params()
mdl = bs.VehicleModel(sp.P_NOMINAL)
rng = np.random.default_rng(0)


def xdot(x, tau=np.zeros(6), p=P):
    return (np.asarray(sp.VNEXT(x, tau, p, H, np.zeros(6))).ravel() - x) / H


def report(label, err, tol):
    ok = err < tol
    print(f"[{'PASS' if ok else 'FAIL'}] {label:52s} max err = {err:.2e}")
    return ok


ok = True
# ---- M ----
x0 = np.zeros(12); x0[2] = 5.0
base = xdot(x0)[6:]
Minv = np.column_stack([xdot(x0, np.eye(6)[i])[6:] - base for i in range(6)])
ok &= report("M (plant) vs M (controller)", np.abs(np.linalg.inv(Minv) - mdl.M).max(), 1e-4)

# ---- g(eta) at random poses and depths (incl. the 0-3 m buoyancy ramp) ----
e = 0.0
for _ in range(50):
    x = np.zeros(12); x[2] = rng.uniform(0.1, 8); x[3:6] = rng.uniform(-0.7, 0.7, 3)
    e = max(e, np.abs(-mdl.M @ xdot(x)[6:] - mdl.g(x[:6])).max())
ok &= report("g(eta) plant vs controller", e, 1e-4)

# ---- C(nu)nu + D(nu)nu ----
e = 0.0
for _ in range(50):
    x = np.zeros(12); x[2] = 5.0; x[6:] = rng.uniform(-0.6, 0.6, 6)
    nu = x[6:]
    plant_n = -mdl.M @ xdot(x)[6:] - mdl.g(x[:6])
    e = max(e, np.abs(plant_n - (mdl.C(nu) + mdl.D(nu)) @ nu).max())
ok &= report("C(nu)nu + D(nu)nu plant vs controller", e, 1e-3)
e = max(np.abs(mdl.C(v) + mdl.C(v).T).max() for v in rng.uniform(-1, 1, (50, 6)))
ok &= report("C skew-symmetric: max|C + C^T|", e, 1e-12)

# ---- kinematics ----
e = eR = 0.0
for _ in range(50):
    x = np.zeros(12); x[2] = 5.0; x[3:6] = rng.uniform(-1.2, 1.2, 3); x[6:] = rng.uniform(-0.5, 0.5, 6)
    e = max(e, np.abs(xdot(x)[:6] - bs.J(x[:6]) @ x[6:]).max())
    R = bs.J(x[:6])[:3, :3]
    eR = max(eR, np.abs(R @ R.T - np.eye(3)).max(), abs(np.linalg.det(R) - 1))
    eR = max(eR, np.abs(bs.J_inv(x[:6]) @ bs.J(x[:6]) - np.eye(6)).max())
# error is O(H) from the finite difference (it shrinks 10x per 10x smaller H)
ok &= report("plant uses eta_dot = J(eta) nu", e, 1e-4)
ok &= report("R R^T = I, det R = 1, J^-1 J = I", eR, 1e-12)

# ---- analytic derivatives vs finite differences ----
e1 = e2 = 0.0
for _ in range(50):
    eta = rng.uniform(-0.8, 0.8, 6); nu = rng.uniform(-0.5, 0.5, 6)
    h = 1e-6
    eta_p = eta + h * bs.J(eta) @ nu
    e1 = max(e1, np.abs((bs.J(eta_p) - bs.J(eta)) / h - bs.J_dot(eta, nu)).max())
    e2 = max(e2, np.abs((bs.J_inv(eta_p) - bs.J_inv(eta)) / h - bs.J_inv_dot(eta, nu)).max())
ok &= report("analytic J_dot vs finite difference", e1, 1e-4)
ok &= report("analytic J_inv_dot vs finite difference", e2, 1e-4)

# ---- current: plant damping uses relative velocity nu_r = nu - nu_c ----
vc = np.array([0.2, 0, 0, 0, 0, 0])
x = np.zeros(12); x[2] = 5.0
nd_cur = -mdl.M @ xdot(x, p=sp.plant_params(current=vc))[6:] - mdl.g(x[:6])
nu_r = -vc
pred = (mdl.C(nu_r) + mdl.D(nu_r)) @ nu_r
print(f"       current 0.2 m/s in x, vehicle at rest: plant force = {nd_cur.round(3)}")
print(f"       model with nu_r = nu - nu_c          : predicted   = {pred.round(3)}")
ok &= report("current enters via relative velocity", np.abs(nd_cur - pred).max(), 1e-3)

print("\nALL CHECKS PASSED" if ok else "\nSOME CHECKS FAILED")
sys.exit(0 if ok else 1)
